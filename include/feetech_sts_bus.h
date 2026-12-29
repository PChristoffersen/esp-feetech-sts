/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

/**
 * @file feetech_sts_bus.h
 * @brief Bus handle and raw STS protocol instructions.
 *
 * All functions block in the calling task and are thread-safe: each bus has a
 * recursive mutex that every transaction takes. Do not call from an ISR.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <hal/uart_types.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Default time a servo gets to start its reply, on top of the reply's wire time. */
#define FSTS_DEFAULT_REPLY_TIMEOUT_US   2000
/**
 * Default time a servo gets to acknowledge a write to EEPROM addresses. While
 * the EEPROM is unlocked the servo commits the value to flash before replying:
 * about 38 ms when a bit changes from 0 to 1, about 2 ms otherwise.
 */
#define FSTS_DEFAULT_EEPROM_WRITE_TIMEOUT_US 100000
/** Extra time allowed per servo in a SYNC READ, for each servo's turnaround. */
#define FSTS_SYNC_READ_SERVO_SLACK_US   300
/** Most IDs one SYNC READ request can address. */
#define FSTS_SYNC_READ_MAX_IDS          251

typedef struct fsts_bus_t *fsts_bus_handle_t;

typedef struct {
    uart_port_t uart_port;
    int tx_gpio;                  /**< GPIO number or UART_PIN_NO_CHANGE */
    int rx_gpio;                  /**< GPIO number or UART_PIN_NO_CHANGE */
    uint32_t baud_rate;           /**< 0 keeps the rate of an already installed driver */
    uint32_t reply_timeout_us;    /**< Time for a servo to start replying, on top of wire time */
    uint32_t eeprom_write_timeout_us; /**< Reply timeout of writes that touch EEPROM addresses (below FSTS_RAM_START) */
    bool tx_echo;                 /**< Adapter echoes transmitted bytes back on RX */
    bool write_ack;               /**< WRITE/REG WRITE/ACTION to one ID wait for the status reply */
    bool install_driver;          /**< Install and own the UART driver; false attaches to an installed one */
    int intr_alloc_flags;         /**< Passed to uart_driver_install() */
    size_t rx_buffer_size;        /**< UART RX ring buffer size; bounds split-phase SYNC READ replies */
    uint8_t rx_full_threshold;    /**< UART RX FIFO full threshold, 0 keeps the driver default */
} fsts_bus_config_t;

#define FSTS_BUS_DEFAULT_CONFIG(port, tx, rx) {         \
    .uart_port = (port),                                \
    .tx_gpio = (tx),                                    \
    .rx_gpio = (rx),                                    \
    .baud_rate = 1000000,                               \
    .reply_timeout_us = FSTS_DEFAULT_REPLY_TIMEOUT_US,  \
    .eeprom_write_timeout_us = FSTS_DEFAULT_EEPROM_WRITE_TIMEOUT_US, \
    .tx_echo = false,                                   \
    .write_ack = true,                                  \
    .install_driver = true,                             \
    .intr_alloc_flags = 0,                              \
    .rx_buffer_size = 512,                              \
    .rx_full_threshold = 0,                             \
}

typedef struct {
    uint64_t tx_bytes;            /**< Everything transmitted, plus bytes credited with fsts_bus_add_raw_bytes() */
    uint64_t rx_bytes;            /**< Everything received, including flushed bytes */
    uint32_t transactions;
    uint32_t timeouts;            /**< Expected replies that did not arrive */
    uint32_t checksum_errors;
    uint32_t invalid_responses;   /**< Unexpected ID, length or echo */
} fsts_bus_stats_t;

/* --------------------------------------------------------------------------
 * Bus management
 * -------------------------------------------------------------------------- */

esp_err_t fsts_bus_new(const fsts_bus_config_t *config, fsts_bus_handle_t *ret_bus);

/** Delete the bus. Uninstalls the UART driver if the bus installed it. */
esp_err_t fsts_bus_del(fsts_bus_handle_t bus);

/** Change the UART bit rate. Does not change any servo. */
esp_err_t fsts_bus_set_baud_rate(fsts_bus_handle_t bus, uint32_t baud_rate);
esp_err_t fsts_bus_get_baud_rate(fsts_bus_handle_t bus, uint32_t *baud_rate);

/**
 * Hold the bus across several calls so other tasks cannot interleave. The lock
 * is recursive. While holding it the application may also use the UART
 * directly (fsts_bus_get_uart_port()); it must leave the UART at the bit rate
 * known to the bus (or call fsts_bus_set_baud_rate()).
 */
esp_err_t fsts_bus_lock(fsts_bus_handle_t bus, TickType_t timeout);
esp_err_t fsts_bus_unlock(fsts_bus_handle_t bus);
uart_port_t fsts_bus_get_uart_port(fsts_bus_handle_t bus);

esp_err_t fsts_bus_get_stats(fsts_bus_handle_t bus, fsts_bus_stats_t *stats);
esp_err_t fsts_bus_reset_stats(fsts_bus_handle_t bus);
/** Credit bytes moved by direct UART use (e.g. passthrough) to the statistics. */
esp_err_t fsts_bus_add_raw_bytes(fsts_bus_handle_t bus, size_t tx_bytes, size_t rx_bytes);

/* --------------------------------------------------------------------------
 * Instructions
 *
 * status (optional) receives the status byte of the reply (FSTS_STATUS_* bits).
 * A non-zero status does not fail the call.
 * -------------------------------------------------------------------------- */

esp_err_t fsts_ping(fsts_bus_handle_t bus, uint8_t id, uint8_t *status);

/**
 * Ping the broadcast ID. Every servo answers, so this identifies the servo when
 * exactly one is connected.
 *
 * @return ESP_OK with *id when exactly one clean reply arrived,
 *         ESP_ERR_NOT_FOUND when nothing answered,
 *         ESP_ERR_INVALID_STATE when more than one servo answered (collision,
 *         bad checksum or extra bytes).
 */
esp_err_t fsts_ping_broadcast(fsts_bus_handle_t bus, uint8_t *id, uint8_t *status);

esp_err_t fsts_read(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, uint8_t *data, uint8_t len,
                    uint8_t *status);
/**
 * Write registers. Broadcast writes and buses with write_ack = false do not wait for a reply.
 * Writes that touch EEPROM addresses wait up to eeprom_write_timeout_us for the acknowledgement.
 */
esp_err_t fsts_write(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len,
                     uint8_t *status);
/** Stage a write that takes effect on fsts_action(). */
esp_err_t fsts_reg_write(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len,
                         uint8_t *status);
/** Execute staged writes; usually sent to FSTS_BROADCAST_ID. */
esp_err_t fsts_action(fsts_bus_handle_t bus, uint8_t id);

esp_err_t fsts_read_u8(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, uint8_t *value);
esp_err_t fsts_read_u16(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, uint16_t *value);
esp_err_t fsts_write_u8(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, uint8_t value);
esp_err_t fsts_write_u16(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, uint16_t value);

/**
 * Write data_len bytes at addr on several servos in one broadcast frame.
 * data holds count * data_len bytes, in the order of ids. Fails with
 * ESP_ERR_INVALID_SIZE when the frame would be too long; it is never split.
 */
esp_err_t fsts_sync_write(fsts_bus_handle_t bus, uint8_t addr, uint8_t data_len,
                          const uint8_t *ids, size_t count, const uint8_t *data);

/**
 * Read data_len bytes at addr from several servos. Long ID lists are split
 * into several requests. data receives count * data_len bytes in the order of
 * ids. results/statuses (optional, count entries) receive each servo's result
 * and status byte.
 *
 * @return ESP_OK when every servo answered, ESP_FAIL when some did not (the
 *         others' data is still valid), or an argument/bus error.
 */
esp_err_t fsts_sync_read(fsts_bus_handle_t bus, uint8_t addr, uint8_t data_len,
                         const uint8_t *ids, size_t count, uint8_t *data,
                         esp_err_t *results, uint8_t *statuses);

/* --------------------------------------------------------------------------
 * Split-phase SYNC READ
 *
 * fsts_sync_read_start() sends the request and returns while still holding the
 * bus lock; the replies collect in the UART RX buffer. From the same task,
 * fsts_sync_read_next() may then take results one servo at a time, and
 * fsts_sync_read_finish() (taking any remaining results) or
 * fsts_sync_read_abort() (dropping them) ends the read and releases the bus.
 * Until then, other calls from that task fail with ESP_ERR_INVALID_STATE and
 * other tasks block. The reply deadline counts from when the request was sent.
 * -------------------------------------------------------------------------- */

typedef struct {
    uint8_t addr;
    uint8_t data_len;
    const uint8_t *ids;           /**< Must stay valid until finish/abort */
    size_t count;
    int64_t sent_at_us;
    /* Private reply tracking */
    size_t remaining;
    bool timed_out;
    uint32_t answered[(FSTS_SYNC_READ_MAX_IDS + 31) / 32];
} fsts_sync_read_txn_t;

/** Fails with ESP_ERR_INVALID_SIZE when the IDs do not fit one frame or the replies do not fit the RX buffer. */
esp_err_t fsts_sync_read_start(fsts_bus_handle_t bus, uint8_t addr, uint8_t data_len,
                               const uint8_t *ids, size_t count, fsts_sync_read_txn_t *txn);
/**
 * Take the next servo's result, in the order the replies arrive. Once the
 * deadline passes, the servos that did not answer are reported one per call
 * with ESP_ERR_TIMEOUT, in ID-array order. Does not release the bus; end the
 * read with fsts_sync_read_finish() or fsts_sync_read_abort().
 *
 * @param[out] index  Index into ids of the servo the result belongs to, or
 *                    SIZE_MAX when no servo result is returned.
 * @param[out] data   Receives that servo's data_len bytes (on ESP_OK only).
 * @param[out] status Optional; receives its status byte (on ESP_OK only).
 * @return The servo's result: ESP_OK, ESP_ERR_TIMEOUT, ESP_ERR_INVALID_CRC or
 *         ESP_ERR_INVALID_RESPONSE. With *index == SIZE_MAX: ESP_ERR_NOT_FOUND
 *         when every servo's result has been returned, ESP_ERR_INVALID_STATE
 *         when txn is not pending in this task, or a UART error.
 */
esp_err_t fsts_sync_read_next(fsts_bus_handle_t bus, fsts_sync_read_txn_t *txn, size_t *index, uint8_t *data,
                              uint8_t *status);
/**
 * Same results as fsts_sync_read() for the servos not yet returned by
 * fsts_sync_read_next(); their entries in data/results/statuses are left
 * untouched. data may be NULL to discard the remaining replies' data. Returns
 * ESP_OK at once when nothing remains. Releases the bus.
 */
esp_err_t fsts_sync_read_finish(fsts_bus_handle_t bus, fsts_sync_read_txn_t *txn, uint8_t *data,
                                esp_err_t *results, uint8_t *statuses);
/** Wait for the outstanding replies (or the reply deadline), drop them and release the bus. */
esp_err_t fsts_sync_read_abort(fsts_bus_handle_t bus, fsts_sync_read_txn_t *txn);

#ifdef __cplusplus
}
#endif
