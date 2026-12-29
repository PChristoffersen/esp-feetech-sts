/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include <driver/uart.h>
#include <esp_check.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "feetech_sts_bus.h"
#include "fsts_packet.h"

static const char *TAG = "fsts_bus";

#define RX_CHUNK_SIZE           64
#define RX_TIMEOUT_SYMBOLS      2
#define TX_DONE_MARGIN_US       2000
#define ECHO_MARGIN_US          1000
#define RECEIVE_FRAME_BY_FRAME  0

struct fsts_bus_t {
    fsts_bus_config_t config;
    uint32_t baud_rate;
    bool owns_driver;
    fsts_sync_read_txn_t *pending; /* Split-phase SYNC READ in progress */
    SemaphoreHandle_t mutex;
    fsts_bus_stats_t stats;
    fsts_decoder_t decoder;
    uint8_t frame[FSTS_FRAME_MAX_SIZE];
    uint8_t rx_chunk[RX_CHUNK_SIZE];
};

/* Called for each frame received. Returns true when reception is complete. */
typedef bool (*frame_handler_t)(fsts_bus_handle_t bus, fsts_decode_result_t result, void *ctx);

/* --------------------------------------------------------------------------
 * Helpers
 * -------------------------------------------------------------------------- */

static inline bool valid_id(uint8_t id)
{
    return id <= FSTS_MAX_ID;
}

static int64_t wire_time_us(const fsts_bus_handle_t bus, size_t bytes)
{
    // 10 bits per byte (8N1), rounded up
    return ((int64_t)bytes * 10 * 1000000 + bus->baud_rate - 1) / bus->baud_rate;
}

static TickType_t us_to_ticks(int64_t us)
{
    if (us <= 0) {
        return 0;
    }
    const int64_t ticks = (us * configTICK_RATE_HZ + 999999) / 1000000;
    return ticks > 0 ? (TickType_t)ticks : 1;
}

static void take_mutex(fsts_bus_handle_t bus)
{
    assert(!xPortInIsrContext());
    xSemaphoreTakeRecursive(bus->mutex, portMAX_DELAY);
}

static void give_mutex(fsts_bus_handle_t bus)
{
    xSemaphoreGiveRecursive(bus->mutex);
}

/* Take the bus for a transaction; refused while a split-phase read is pending. */
static esp_err_t acquire(fsts_bus_handle_t bus)
{
    take_mutex(bus);
    if (bus->pending) {
        give_mutex(bus);
        return ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
}

static bool owns_mutex(fsts_bus_handle_t bus)
{
    return xSemaphoreGetMutexHolder(bus->mutex) == xTaskGetCurrentTaskHandle();
}

static void flush_rx(fsts_bus_handle_t bus)
{
    size_t buffered = 0;
    if (uart_get_buffered_data_len(bus->config.uart_port, &buffered) == ESP_OK) {
        bus->stats.rx_bytes += buffered;
    }
    uart_flush_input(bus->config.uart_port);
}

/* Read count bytes before deadline; returns the number read. */
static int read_until(fsts_bus_handle_t bus, uint8_t *buf, size_t count, int64_t deadline_us)
{
    size_t got = 0;
    while (got < count) {
        const int64_t remaining = deadline_us - esp_timer_get_time();
        const int n = uart_read_bytes(bus->config.uart_port, buf + got, count - got, us_to_ticks(remaining));
        if (n < 0) {
            return n;
        }
        got += (size_t)n;
        if (n == 0 && remaining <= 0) {
            break;
        }
    }
    bus->stats.rx_bytes += got;
    return (int)got;
}

/* Flush RX, transmit the frame in bus->frame and wait until it is on the wire. */
static esp_err_t send_frame(fsts_bus_handle_t bus, size_t size, int64_t *sent_at_us)
{
    const uart_port_t port = bus->config.uart_port;

    ESP_LOG_BUFFER_HEX_LEVEL(TAG, bus->frame, size, ESP_LOG_VERBOSE);
    flush_rx(bus);
    const int written = uart_write_bytes(port, bus->frame, size);
    if (written != (int)size) {
        return ESP_FAIL;
    }
    bus->stats.tx_bytes += size;
    bus->stats.transactions++;

    const int64_t tx_time = wire_time_us(bus, size);
    ESP_RETURN_ON_ERROR(uart_wait_tx_done(port, us_to_ticks(tx_time + TX_DONE_MARGIN_US) + 1), TAG,
                        "TX did not complete");
    *sent_at_us = esp_timer_get_time();

    if (bus->config.tx_echo) {
        const int64_t deadline = *sent_at_us + ECHO_MARGIN_US;
        size_t compared = 0;
        while (compared < size) {
            const size_t chunk = size - compared > RX_CHUNK_SIZE ? RX_CHUNK_SIZE : size - compared;
            const int n = read_until(bus, bus->rx_chunk, chunk, deadline);
            if (n != (int)chunk || memcmp(bus->rx_chunk, bus->frame + compared, chunk) != 0) {
                bus->stats.invalid_responses++;
                ESP_LOGD(TAG, "TX echo mismatch");
                return ESP_ERR_INVALID_RESPONSE;
            }
            compared += chunk;
        }
    }
    return ESP_OK;
}

/*
 * Feed received bytes through the decoder until the handler reports completion
 * or the deadline passes. Bytes already buffered are still processed after the
 * deadline. expected_bytes sizes the reads so they return as soon as the
 * expected replies are complete. RECEIVE_FRAME_BY_FRAME never reads past the
 * end of a frame, so the bytes after the frame that completes stay buffered.
 */
static esp_err_t receive(fsts_bus_handle_t bus, int64_t deadline_us, size_t expected_bytes,
                         frame_handler_t handler, void *ctx, size_t *consumed_bytes)
{
    size_t consumed = 0;
    fsts_decoder_reset(&bus->decoder);
    esp_err_t err = ESP_ERR_TIMEOUT;
    while (true) {
        const int64_t remaining = deadline_us - esp_timer_get_time();
        size_t want = expected_bytes == RECEIVE_FRAME_BY_FRAME ? fsts_decoder_safe_read_len(&bus->decoder)
                    : expected_bytes > consumed ? expected_bytes - consumed : 1;
        if (want > RX_CHUNK_SIZE) {
            want = RX_CHUNK_SIZE;
        }
        const int n = uart_read_bytes(bus->config.uart_port, bus->rx_chunk, want, us_to_ticks(remaining));
        if (n < 0) {
            err = ESP_FAIL;
            break;
        }
        if (n == 0) {
            if (remaining <= 0) {
                break;
            }
            continue;
        }
        bus->stats.rx_bytes += (size_t)n;
        consumed += (size_t)n;
        ESP_LOG_BUFFER_HEX_LEVEL(TAG, bus->rx_chunk, n, ESP_LOG_VERBOSE);
        for (int i = 0; i < n; i++) {
            const fsts_decode_result_t result = fsts_decoder_step(&bus->decoder, bus->rx_chunk[i]);
            if (result == FSTS_DECODE_BAD_CHECKSUM) {
                bus->stats.checksum_errors++;
            }
            if (result != FSTS_DECODE_NONE && handler(bus, result, ctx)) {
                err = ESP_OK;
                goto done;
            }
        }
    }
done:
    if (consumed_bytes) {
        *consumed_bytes = consumed;
    }
    return err;
}

/* --------------------------------------------------------------------------
 * Single-reply transactions
 * -------------------------------------------------------------------------- */

typedef struct {
    uint8_t id;
    uint8_t *data;
    size_t len;
    uint8_t status;
    esp_err_t result;
} single_reply_t;

static bool handle_single_reply(fsts_bus_handle_t bus, fsts_decode_result_t result, void *ctx)
{
    single_reply_t *reply = ctx;
    const fsts_decoder_t *dec = &bus->decoder;
    if (result == FSTS_DECODE_BAD_CHECKSUM) {
        reply->result = ESP_ERR_INVALID_CRC;
        return true;
    }
    if (fsts_decoder_frame_id(dec) != reply->id || fsts_decoder_frame_param_count(dec) != reply->len) {
        bus->stats.invalid_responses++;
        reply->result = ESP_ERR_INVALID_RESPONSE;
        return true;
    }
    reply->status = fsts_decoder_frame_code(dec);
    if (reply->len) {
        memcpy(reply->data, fsts_decoder_frame_params(dec), reply->len);
    }
    reply->result = ESP_OK;
    return true;
}

/*
 * Send the request whose parameters are already in bus->frame and optionally
 * wait for a reply with reply_len parameter bytes. The caller holds the bus.
 */
static esp_err_t transact_timeout(fsts_bus_handle_t bus, uint8_t id, uint8_t instruction, size_t param_count,
                                  bool expect_reply, uint8_t *reply_data, size_t reply_len, uint8_t *status,
                                  uint32_t reply_timeout_us)
{
    const size_t size = fsts_frame_finish(bus->frame, id, instruction, param_count);
    int64_t sent_at = 0;
    ESP_RETURN_ON_ERROR(send_frame(bus, size, &sent_at), TAG, "send failed");
    if (!expect_reply) {
        return ESP_OK;
    }

    single_reply_t reply = { .id = id, .data = reply_data, .len = reply_len, .result = ESP_ERR_TIMEOUT };
    const size_t expected = reply_len + FSTS_FRAME_OVERHEAD;
    const int64_t deadline = sent_at + reply_timeout_us + wire_time_us(bus, expected);
    esp_err_t err = receive(bus, deadline, expected, handle_single_reply, &reply, NULL);
    if (err == ESP_ERR_TIMEOUT) {
        bus->stats.timeouts++;
    }
    if (err != ESP_OK) {
        return err;
    }
    if (status) {
        *status = reply.status;
    }
    return reply.result;
}

static esp_err_t transact(fsts_bus_handle_t bus, uint8_t id, uint8_t instruction, size_t param_count,
                          bool expect_reply, uint8_t *reply_data, size_t reply_len, uint8_t *status)
{
    return transact_timeout(bus, id, instruction, param_count, expect_reply, reply_data, reply_len, status,
                            bus->config.reply_timeout_us);
}

static esp_err_t write_common(fsts_bus_handle_t bus, uint8_t instruction, uint8_t id, uint8_t addr,
                              const uint8_t *data, uint8_t len, uint8_t *status)
{
    ESP_RETURN_ON_FALSE(bus && data && len > 0 && len <= FSTS_FRAME_MAX_PARAMS - 1, ESP_ERR_INVALID_ARG, TAG,
                        "invalid argument");
    ESP_RETURN_ON_FALSE(valid_id(id) || id == FSTS_BROADCAST_ID, ESP_ERR_INVALID_ARG, TAG, "invalid id");
    ESP_RETURN_ON_ERROR(acquire(bus), TAG, "bus busy");
    uint8_t *params = &bus->frame[FSTS_FRAME_PARAMS_OFFSET];
    params[0] = addr;
    memcpy(&params[1], data, len);
    const bool expect_reply = id != FSTS_BROADCAST_ID && bus->config.write_ack;
    // An unlocked servo commits EEPROM values to flash before it acknowledges
    const uint32_t timeout = addr < FSTS_RAM_START && bus->config.eeprom_write_timeout_us > bus->config.reply_timeout_us
                             ? bus->config.eeprom_write_timeout_us : bus->config.reply_timeout_us;
    const esp_err_t err = transact_timeout(bus, id, instruction, 1u + len, expect_reply, NULL, 0, status, timeout);
    give_mutex(bus);
    return err;
}

/* --------------------------------------------------------------------------
 * Bus management
 * -------------------------------------------------------------------------- */

esp_err_t fsts_bus_new(const fsts_bus_config_t *config, fsts_bus_handle_t *ret_bus)
{
    ESP_RETURN_ON_FALSE(config && ret_bus, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_FALSE(config->uart_port >= 0 && config->uart_port < UART_NUM_MAX, ESP_ERR_INVALID_ARG, TAG,
                        "invalid UART port");
    ESP_RETURN_ON_FALSE(config->install_driver ? config->baud_rate > 0 : true, ESP_ERR_INVALID_ARG, TAG,
                        "baud rate required");

    const uart_port_t port = config->uart_port;
    esp_err_t ret = ESP_OK;
    fsts_bus_handle_t bus = calloc(1, sizeof(*bus));
    ESP_RETURN_ON_FALSE(bus, ESP_ERR_NO_MEM, TAG, "no memory for bus");
    bus->config = *config;
    fsts_decoder_reset(&bus->decoder);

    bus->mutex = xSemaphoreCreateRecursiveMutex();
    ESP_GOTO_ON_FALSE(bus->mutex, ESP_ERR_NO_MEM, fail, TAG, "no memory for mutex");

    if (config->install_driver) {
        ESP_GOTO_ON_FALSE(!uart_is_driver_installed(port), ESP_ERR_INVALID_STATE, fail, TAG,
                          "UART driver already installed");
        ESP_GOTO_ON_FALSE(config->rx_buffer_size > UART_HW_FIFO_LEN(port), ESP_ERR_INVALID_ARG, fail, TAG,
                          "rx_buffer_size must exceed the hardware FIFO");
        const uart_config_t uart_config = {
            .baud_rate = (int)config->baud_rate,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_DEFAULT,
        };
        ESP_GOTO_ON_ERROR(uart_driver_install(port, (int)config->rx_buffer_size, 0, 0, NULL,
                                              config->intr_alloc_flags), fail, TAG, "uart_driver_install failed");
        bus->owns_driver = true;
        ESP_GOTO_ON_ERROR(uart_param_config(port, &uart_config), fail, TAG, "uart_param_config failed");
        ESP_GOTO_ON_ERROR(uart_set_pin(port, config->tx_gpio, config->rx_gpio, UART_PIN_NO_CHANGE,
                                       UART_PIN_NO_CHANGE), fail, TAG, "uart_set_pin failed");
    } else {
        ESP_GOTO_ON_FALSE(uart_is_driver_installed(port), ESP_ERR_INVALID_STATE, fail, TAG,
                          "UART driver not installed");
        if (config->baud_rate > 0) {
            ESP_GOTO_ON_ERROR(uart_set_baudrate(port, config->baud_rate), fail, TAG, "uart_set_baudrate failed");
        }
    }

    ESP_GOTO_ON_ERROR(uart_get_baudrate(port, &bus->baud_rate), fail, TAG, "uart_get_baudrate failed");
    if (config->baud_rate > 0) {
        // Report the requested rate rather than the rate the clock divider achieved
        bus->baud_rate = config->baud_rate;
    }
    ESP_GOTO_ON_ERROR(uart_set_rx_timeout(port, RX_TIMEOUT_SYMBOLS), fail, TAG, "uart_set_rx_timeout failed");
    if (config->rx_full_threshold > 0) {
        ESP_GOTO_ON_ERROR(uart_set_rx_full_threshold(port, config->rx_full_threshold), fail, TAG,
                          "uart_set_rx_full_threshold failed");
    }

    ESP_LOGD(TAG, "bus on UART%d at %" PRIu32 " baud", port, bus->baud_rate);
    *ret_bus = bus;
    return ESP_OK;

fail:
    if (bus->owns_driver) {
        uart_driver_delete(port);
    }
    if (bus->mutex) {
        vSemaphoreDelete(bus->mutex);
    }
    free(bus);
    return ret;
}

esp_err_t fsts_bus_del(fsts_bus_handle_t bus)
{
    ESP_RETURN_ON_FALSE(bus, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_ERROR(acquire(bus), TAG, "split-phase read pending");
    if (bus->owns_driver) {
        uart_driver_delete(bus->config.uart_port);
    }
    give_mutex(bus);
    vSemaphoreDelete(bus->mutex);
    free(bus);
    return ESP_OK;
}

esp_err_t fsts_bus_set_baud_rate(fsts_bus_handle_t bus, uint32_t baud_rate)
{
    ESP_RETURN_ON_FALSE(bus && baud_rate > 0, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_ERROR(acquire(bus), TAG, "bus busy");
    esp_err_t err = uart_set_baudrate(bus->config.uart_port, baud_rate);
    if (err == ESP_OK) {
        bus->baud_rate = baud_rate;
    }
    give_mutex(bus);
    return err;
}

esp_err_t fsts_bus_get_baud_rate(fsts_bus_handle_t bus, uint32_t *baud_rate)
{
    ESP_RETURN_ON_FALSE(bus && baud_rate, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    take_mutex(bus);
    *baud_rate = bus->baud_rate;
    give_mutex(bus);
    return ESP_OK;
}

esp_err_t fsts_bus_lock(fsts_bus_handle_t bus, TickType_t timeout)
{
    ESP_RETURN_ON_FALSE(bus, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    assert(!xPortInIsrContext());
    return xSemaphoreTakeRecursive(bus->mutex, timeout) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT;
}

esp_err_t fsts_bus_unlock(fsts_bus_handle_t bus)
{
    ESP_RETURN_ON_FALSE(bus, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    return xSemaphoreGiveRecursive(bus->mutex) == pdTRUE ? ESP_OK : ESP_ERR_INVALID_STATE;
}

uart_port_t fsts_bus_get_uart_port(fsts_bus_handle_t bus)
{
    return bus ? bus->config.uart_port : UART_NUM_MAX;
}

esp_err_t fsts_bus_get_stats(fsts_bus_handle_t bus, fsts_bus_stats_t *stats)
{
    ESP_RETURN_ON_FALSE(bus && stats, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    take_mutex(bus);
    *stats = bus->stats;
    give_mutex(bus);
    return ESP_OK;
}

esp_err_t fsts_bus_reset_stats(fsts_bus_handle_t bus)
{
    ESP_RETURN_ON_FALSE(bus, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    take_mutex(bus);
    memset(&bus->stats, 0, sizeof(bus->stats));
    give_mutex(bus);
    return ESP_OK;
}

esp_err_t fsts_bus_add_raw_bytes(fsts_bus_handle_t bus, size_t tx_bytes, size_t rx_bytes)
{
    ESP_RETURN_ON_FALSE(bus, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    take_mutex(bus);
    bus->stats.tx_bytes += tx_bytes;
    bus->stats.rx_bytes += rx_bytes;
    give_mutex(bus);
    return ESP_OK;
}

/* --------------------------------------------------------------------------
 * Instructions
 * -------------------------------------------------------------------------- */

esp_err_t fsts_ping(fsts_bus_handle_t bus, uint8_t id, uint8_t *status)
{
    ESP_RETURN_ON_FALSE(bus && valid_id(id), ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_ERROR(acquire(bus), TAG, "bus busy");
    const esp_err_t err = transact(bus, id, FSTS_INST_PING, 0, true, NULL, 0, status);
    give_mutex(bus);
    return err;
}

typedef struct {
    bool done;
    bool bad;
    uint8_t id;
    uint8_t status;
} broadcast_ping_t;

static bool handle_broadcast_ping(fsts_bus_handle_t bus, fsts_decode_result_t result, void *ctx)
{
    broadcast_ping_t *ping = ctx;
    const fsts_decoder_t *dec = &bus->decoder;
    ping->done = true;
    ping->bad = result != FSTS_DECODE_PACKET || fsts_decoder_frame_param_count(dec) != 0 ||
                !valid_id(fsts_decoder_frame_id(dec));
    ping->id = fsts_decoder_frame_id(dec);
    ping->status = fsts_decoder_frame_code(dec);
    return true;
}

esp_err_t fsts_ping_broadcast(fsts_bus_handle_t bus, uint8_t *id, uint8_t *status)
{
    ESP_RETURN_ON_FALSE(bus && id, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_ERROR(acquire(bus), TAG, "bus busy");

    esp_err_t err = ESP_ERR_NOT_FOUND;
    for (int attempt = 0; attempt < 2; attempt++) {
        int64_t sent_at = 0;
        const size_t size = fsts_frame_finish(bus->frame, FSTS_BROADCAST_ID, FSTS_INST_PING, 0);
        err = send_frame(bus, size, &sent_at);
        if (err != ESP_OK) {
            break;
        }
        broadcast_ping_t ping = { 0 };
        size_t consumed = 0;
        const int64_t reply_wire = wire_time_us(bus, FSTS_FRAME_OVERHEAD);
        const int64_t deadline = sent_at + bus->config.reply_timeout_us + reply_wire;
        err = receive(bus, deadline, FSTS_FRAME_OVERHEAD, handle_broadcast_ping, &ping, &consumed);
        if (err == ESP_ERR_TIMEOUT && consumed == 0) {
            bus->stats.timeouts++;
            err = ESP_ERR_NOT_FOUND;
            continue;
        }
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            break;
        }
        if (!ping.done || ping.bad) {
            // Garbage or a corrupted frame: replies collided
            err = ESP_ERR_INVALID_STATE;
            break;
        }
        // Give a second servo time to answer; any further byte means more than one servo
        uint8_t extra;
        const int64_t settle_deadline = esp_timer_get_time() + bus->config.reply_timeout_us + reply_wire;
        if (read_until(bus, &extra, 1, settle_deadline) > 0) {
            err = ESP_ERR_INVALID_STATE;
            break;
        }
        *id = ping.id;
        if (status) {
            *status = ping.status;
        }
        err = ESP_OK;
        break;
    }
    if (err == ESP_ERR_INVALID_STATE) {
        flush_rx(bus);
    }
    give_mutex(bus);
    return err;
}

esp_err_t fsts_read(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, uint8_t *data, uint8_t len,
                    uint8_t *status)
{
    ESP_RETURN_ON_FALSE(bus && data && valid_id(id) && len > 0 && len <= FSTS_FRAME_MAX_PARAMS,
                        ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_ERROR(acquire(bus), TAG, "bus busy");
    uint8_t *params = &bus->frame[FSTS_FRAME_PARAMS_OFFSET];
    params[0] = addr;
    params[1] = len;
    const esp_err_t err = transact(bus, id, FSTS_INST_READ, 2, true, data, len, status);
    give_mutex(bus);
    return err;
}

esp_err_t fsts_write(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len,
                     uint8_t *status)
{
    return write_common(bus, FSTS_INST_WRITE, id, addr, data, len, status);
}

esp_err_t fsts_reg_write(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len,
                         uint8_t *status)
{
    return write_common(bus, FSTS_INST_REG_WRITE, id, addr, data, len, status);
}

esp_err_t fsts_action(fsts_bus_handle_t bus, uint8_t id)
{
    ESP_RETURN_ON_FALSE(bus && (valid_id(id) || id == FSTS_BROADCAST_ID), ESP_ERR_INVALID_ARG, TAG,
                        "invalid argument");
    ESP_RETURN_ON_ERROR(acquire(bus), TAG, "bus busy");
    const bool expect_reply = id != FSTS_BROADCAST_ID && bus->config.write_ack;
    const esp_err_t err = transact(bus, id, FSTS_INST_ACTION, 0, expect_reply, NULL, 0, NULL);
    give_mutex(bus);
    return err;
}

esp_err_t fsts_read_u8(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, uint8_t *value)
{
    return fsts_read(bus, id, addr, value, 1, NULL);
}

esp_err_t fsts_read_u16(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, uint16_t *value)
{
    ESP_RETURN_ON_FALSE(value, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    uint8_t raw[2];
    ESP_RETURN_ON_ERROR(fsts_read(bus, id, addr, raw, sizeof(raw), NULL), TAG, "read failed");
    *value = fsts_get_u16(raw);
    return ESP_OK;
}

esp_err_t fsts_write_u8(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, uint8_t value)
{
    return fsts_write(bus, id, addr, &value, 1, NULL);
}

esp_err_t fsts_write_u16(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, uint16_t value)
{
    uint8_t raw[2];
    fsts_put_u16(raw, value);
    return fsts_write(bus, id, addr, raw, sizeof(raw), NULL);
}

esp_err_t fsts_sync_write(fsts_bus_handle_t bus, uint8_t addr, uint8_t data_len,
                          const uint8_t *ids, size_t count, const uint8_t *data)
{
    ESP_RETURN_ON_FALSE(bus && ids && data && data_len > 0 && count > 0, ESP_ERR_INVALID_ARG, TAG,
                        "invalid argument");
    const size_t param_count = 2 + count * (1u + data_len);
    ESP_RETURN_ON_FALSE(param_count <= FSTS_FRAME_MAX_PARAMS, ESP_ERR_INVALID_SIZE, TAG,
                        "too many servos for one SYNC WRITE");
    for (size_t i = 0; i < count; i++) {
        ESP_RETURN_ON_FALSE(valid_id(ids[i]), ESP_ERR_INVALID_ARG, TAG, "invalid id");
    }
    ESP_RETURN_ON_ERROR(acquire(bus), TAG, "bus busy");
    uint8_t *params = &bus->frame[FSTS_FRAME_PARAMS_OFFSET];
    *params++ = addr;
    *params++ = data_len;
    for (size_t i = 0; i < count; i++) {
        *params++ = ids[i];
        memcpy(params, data + i * data_len, data_len);
        params += data_len;
    }
    const esp_err_t err = transact(bus, FSTS_BROADCAST_ID, FSTS_INST_SYNC_WRITE, param_count, false, NULL, 0,
                                   NULL);
    give_mutex(bus);
    return err;
}

/* --------------------------------------------------------------------------
 * SYNC READ
 * -------------------------------------------------------------------------- */

typedef struct {
    fsts_sync_read_txn_t *txn;
    uint8_t *data;                /* count * data_len bytes, or one servo's bytes when single */
    esp_err_t *results;
    uint8_t *statuses;
    bool single;                  /* Stop after the first reply that matches an unanswered ID */
    size_t index;                 /* Single: index of the matched reply */
    esp_err_t result;             /* Single: its result */
    size_t ok;
} sync_reply_t;

static inline bool is_answered(const fsts_sync_read_txn_t *txn, size_t i)
{
    return txn->answered[i / 32] & (1u << (i % 32));
}

static inline void set_answered(fsts_sync_read_txn_t *txn, size_t i)
{
    txn->answered[i / 32] |= 1u << (i % 32);
    txn->remaining--;
}

static bool handle_sync_reply(fsts_bus_handle_t bus, fsts_decode_result_t result, void *ctx)
{
    sync_reply_t *s = ctx;
    const fsts_decoder_t *dec = &bus->decoder;
    fsts_sync_read_txn_t *txn = s->txn;
    const uint8_t id = fsts_decoder_frame_id(dec);

    size_t index = txn->count;
    for (size_t i = 0; i < txn->count; i++) {
        if (txn->ids[i] == id && !is_answered(txn, i)) {
            index = i;
            break;
        }
    }
    if (index == txn->count) {
        if (result == FSTS_DECODE_PACKET) {
            bus->stats.invalid_responses++;
        }
        return false;
    }

    esp_err_t err = ESP_OK;
    if (result == FSTS_DECODE_BAD_CHECKSUM) {
        err = ESP_ERR_INVALID_CRC;
    } else if (fsts_decoder_frame_param_count(dec) != txn->data_len) {
        bus->stats.invalid_responses++;
        err = ESP_ERR_INVALID_RESPONSE;
    } else {
        const size_t slot = s->single ? 0 : index;
        if (s->data) {
            memcpy(s->data + slot * txn->data_len, fsts_decoder_frame_params(dec), txn->data_len);
        }
        if (s->statuses) {
            s->statuses[slot] = fsts_decoder_frame_code(dec);
        }
        s->ok++;
    }
    if (s->results) {
        s->results[index] = err;
    }
    s->index = index;
    s->result = err;
    set_answered(txn, index);
    return s->single || txn->remaining == 0;
}

static size_t sync_reply_bytes(size_t count, uint8_t data_len)
{
    return count * (data_len + (size_t)FSTS_FRAME_OVERHEAD);
}

esp_err_t fsts_sync_read_start(fsts_bus_handle_t bus, uint8_t addr, uint8_t data_len,
                               const uint8_t *ids, size_t count, fsts_sync_read_txn_t *txn)
{
    ESP_RETURN_ON_FALSE(bus && ids && txn && count > 0 && data_len > 0 && data_len <= FSTS_FRAME_MAX_PARAMS,
                        ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_FALSE(count <= FSTS_SYNC_READ_MAX_IDS, ESP_ERR_INVALID_SIZE, TAG,
                        "too many servos for one SYNC READ");
    ESP_RETURN_ON_FALSE(sync_reply_bytes(count, data_len) <= bus->config.rx_buffer_size, ESP_ERR_INVALID_SIZE,
                        TAG, "replies do not fit the RX buffer");
    for (size_t i = 0; i < count; i++) {
        ESP_RETURN_ON_FALSE(valid_id(ids[i]), ESP_ERR_INVALID_ARG, TAG, "invalid id");
    }
    ESP_RETURN_ON_ERROR(acquire(bus), TAG, "bus busy");

    uint8_t *params = &bus->frame[FSTS_FRAME_PARAMS_OFFSET];
    params[0] = addr;
    params[1] = data_len;
    memcpy(&params[2], ids, count);
    const size_t size = fsts_frame_finish(bus->frame, FSTS_BROADCAST_ID, FSTS_INST_SYNC_READ, 2 + count);
    int64_t sent_at = 0;
    const esp_err_t err = send_frame(bus, size, &sent_at);
    if (err != ESP_OK) {
        give_mutex(bus);
        return err;
    }

    *txn = (fsts_sync_read_txn_t) {
        .addr = addr,
        .data_len = data_len,
        .ids = ids,
        .count = count,
        .sent_at_us = sent_at,
        .remaining = count,
    };
    // Keep the mutex until the last result, finish or abort
    bus->pending = txn;
    return ESP_OK;
}

static int64_t sync_read_deadline(fsts_bus_handle_t bus, const fsts_sync_read_txn_t *txn)
{
    return txn->sent_at_us + bus->config.reply_timeout_us +
           wire_time_us(bus, sync_reply_bytes(txn->count, txn->data_len)) +
           (int64_t)txn->count * FSTS_SYNC_READ_SERVO_SLACK_US;
}

static esp_err_t check_pending(fsts_bus_handle_t bus, const fsts_sync_read_txn_t *txn)
{
    ESP_RETURN_ON_FALSE(bus->pending == txn && owns_mutex(bus), ESP_ERR_INVALID_STATE, TAG,
                        "no split-phase read pending in this task");
    return ESP_OK;
}

static void end_pending(fsts_bus_handle_t bus)
{
    bus->pending = NULL;
    give_mutex(bus);
}

esp_err_t fsts_sync_read_next(fsts_bus_handle_t bus, fsts_sync_read_txn_t *txn, size_t *index, uint8_t *data,
                              uint8_t *status)
{
    ESP_RETURN_ON_FALSE(bus && txn && index && data, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    *index = SIZE_MAX;
    ESP_RETURN_ON_ERROR(check_pending(bus, txn), TAG, "not pending");
    if (txn->remaining == 0) {
        return ESP_ERR_NOT_FOUND;
    }

    sync_reply_t s = {
        .txn = txn,
        .data = data,
        .statuses = status,
        .single = true,
    };
    esp_err_t err = ESP_ERR_TIMEOUT;
    if (!txn->timed_out) {
        err = receive(bus, sync_read_deadline(bus, txn), RECEIVE_FRAME_BY_FRAME, handle_sync_reply, &s, NULL);
        if (err == ESP_ERR_TIMEOUT) {
            txn->timed_out = true;
        } else if (err != ESP_OK) {
            return err;
        }
    }
    if (err == ESP_ERR_TIMEOUT) {
        // Report the missing servos one by one, in ID-array order
        size_t i = 0;
        while (is_answered(txn, i)) {
            i++;
        }
        set_answered(txn, i);
        bus->stats.timeouts++;
        s.index = i;
        s.result = ESP_ERR_TIMEOUT;
    }
    *index = s.index;
    return s.result;
}

esp_err_t fsts_sync_read_finish(fsts_bus_handle_t bus, fsts_sync_read_txn_t *txn, uint8_t *data,
                                esp_err_t *results, uint8_t *statuses)
{
    ESP_RETURN_ON_FALSE(bus && txn, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_ERROR(check_pending(bus, txn), TAG, "not pending");

    sync_reply_t s = {
        .txn = txn,
        .data = data,
        .results = results,
        .statuses = statuses,
    };
    const size_t outstanding = txn->remaining;
    if (results) {
        for (size_t i = 0; i < txn->count; i++) {
            if (!is_answered(txn, i)) {
                results[i] = ESP_ERR_TIMEOUT;
            }
        }
    }
    esp_err_t err = ESP_OK;
    if (outstanding > 0) {
        const size_t expected = sync_reply_bytes(outstanding, txn->data_len);
        err = receive(bus, sync_read_deadline(bus, txn), expected, handle_sync_reply, &s, NULL);
    }
    bus->stats.timeouts += txn->remaining;
    end_pending(bus);

    if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
        return err;
    }
    return s.ok == outstanding ? ESP_OK : ESP_FAIL;
}

static bool count_replies(fsts_bus_handle_t bus, fsts_decode_result_t result, void *ctx)
{
    size_t *remaining = ctx;
    return --(*remaining) == 0;
}

esp_err_t fsts_sync_read_abort(fsts_bus_handle_t bus, fsts_sync_read_txn_t *txn)
{
    ESP_RETURN_ON_FALSE(bus && txn, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_ERROR(check_pending(bus, txn), TAG, "not pending");
    // Let the servos finish replying so the next transmission does not collide with them
    size_t remaining = txn->remaining;
    if (remaining > 0 && !txn->timed_out) {
        receive(bus, sync_read_deadline(bus, txn), sync_reply_bytes(remaining, txn->data_len), count_replies,
                &remaining, NULL);
    }
    flush_rx(bus);
    end_pending(bus);
    return ESP_OK;
}

esp_err_t fsts_sync_read(fsts_bus_handle_t bus, uint8_t addr, uint8_t data_len,
                         const uint8_t *ids, size_t count, uint8_t *data,
                         esp_err_t *results, uint8_t *statuses)
{
    ESP_RETURN_ON_FALSE(bus && ids && data && count > 0 && data_len > 0, ESP_ERR_INVALID_ARG, TAG,
                        "invalid argument");
    size_t per_request = bus->config.rx_buffer_size / sync_reply_bytes(1, data_len);
    if (per_request > FSTS_SYNC_READ_MAX_IDS) {
        per_request = FSTS_SYNC_READ_MAX_IDS;
    }
    ESP_RETURN_ON_FALSE(per_request > 0, ESP_ERR_INVALID_SIZE, TAG, "reply does not fit the RX buffer");

    ESP_RETURN_ON_ERROR(acquire(bus), TAG, "bus busy");
    esp_err_t overall = ESP_OK;
    for (size_t first = 0; first < count; first += per_request) {
        const size_t n = count - first < per_request ? count - first : per_request;
        fsts_sync_read_txn_t txn;
        esp_err_t err = fsts_sync_read_start(bus, addr, data_len, ids + first, n, &txn);
        if (err == ESP_OK) {
            err = fsts_sync_read_finish(bus, &txn, data + first * data_len, results ? results + first : NULL,
                                        statuses ? statuses + first : NULL);
        } else if (results) {
            for (size_t i = 0; i < n; i++) {
                results[first + i] = err;
            }
        }
        if (err == ESP_FAIL) {
            overall = ESP_FAIL;
        } else if (err != ESP_OK) {
            overall = err;
            break;
        }
    }
    give_mutex(bus);
    return overall;
}
