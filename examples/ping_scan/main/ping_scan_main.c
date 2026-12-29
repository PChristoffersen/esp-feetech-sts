/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Checks the adapter for TX echo, identifies a lone servo with a broadcast
 * ping and scans all IDs, printing basic information for each servo found.
 */
#include <inttypes.h>
#include <stdio.h>

#include <driver/uart.h>
#include <esp_check.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "feetech_sts.h"

static const char *TAG = "ping_scan";

/*
 * Ping an ID nobody uses directly on the UART: with no servo answering, any
 * byte received is the adapter echoing our own transmission.
 */
static void check_tx_echo(fsts_bus_handle_t bus)
{
    static const uint8_t ping_253[] = { 0xFF, 0xFF, 0xFD, 0x02, 0x01, 0xFF };
    const uart_port_t port = fsts_bus_get_uart_port(bus);
    uint8_t rx[16];

    fsts_bus_lock(bus, portMAX_DELAY);
    uart_flush_input(port);
    uart_write_bytes(port, ping_253, sizeof(ping_253));
    uart_wait_tx_done(port, pdMS_TO_TICKS(10));
    const int n = uart_read_bytes(port, rx, sizeof(rx), pdMS_TO_TICKS(5));
    fsts_bus_add_raw_bytes(bus, sizeof(ping_253), n > 0 ? n : 0);
    fsts_bus_unlock(bus);

    if (n <= 0) {
        ESP_LOGI(TAG, "TX echo check: no bytes received, adapter does not echo");
    } else {
        ESP_LOGW(TAG, "TX echo check: %d bytes received, adapter may echo (set tx_echo)", n);
        ESP_LOG_BUFFER_HEX(TAG, rx, n);
    }
}

static bool print_servo(uint8_t id, uint8_t status, void *ctx)
{
    fsts_bus_handle_t bus = ctx;
    fsts_info_t info = { 0 };
    uint8_t eeprom[FSTS_EEPROM_SIZE];
    uint8_t ram[FSTS_RAM_SIZE];

    if (fsts_read_info(bus, id, &info) != ESP_OK ||
            fsts_read(bus, id, FSTS_EEPROM_START, eeprom, sizeof(eeprom), NULL) != ESP_OK ||
            fsts_read(bus, id, FSTS_RAM_START, ram, sizeof(ram), NULL) != ESP_OK) {
        ESP_LOGW(TAG, "  ID %3u: answered ping but reads failed", id);
        return true;
    }
    ESP_LOGI(TAG, "  ID %3u: model %u fw %u.%u mode %u offset %d pos %d voltage %.1f V temp %u C status 0x%02x",
             id, info.model, info.firmware_major, info.firmware_minor,
             fsts_reg_u8(eeprom, FSTS_EEPROM_START, FSTS_REG_MODE),
             fsts_reg_position_offset(eeprom, FSTS_EEPROM_START),
             fsts_reg_present_position(ram, FSTS_RAM_START),
             fsts_voltage_to_volts(fsts_reg_u8(ram, FSTS_RAM_START, FSTS_REG_PRESENT_VOLTAGE)),
             fsts_reg_u8(ram, FSTS_RAM_START, FSTS_REG_PRESENT_TEMPERATURE), status);
    return true;
}

static void scan(fsts_bus_handle_t bus)
{
    uint32_t baud = 0;
    fsts_bus_get_baud_rate(bus, &baud);
    ESP_LOGI(TAG, "Scanning IDs %d-%d at %" PRIu32 " baud", FSTS_MIN_ID, FSTS_MAX_ID, baud);
    const int64_t start = esp_timer_get_time();
    ESP_ERROR_CHECK(fsts_scan(bus, FSTS_MIN_ID, FSTS_MAX_ID, print_servo, bus));
    ESP_LOGI(TAG, "Scan took %" PRId64 " ms", (esp_timer_get_time() - start) / 1000);
}

void app_main(void)
{
    fsts_bus_config_t config = FSTS_BUS_DEFAULT_CONFIG(CONFIG_EXAMPLE_UART_PORT, CONFIG_EXAMPLE_TX_GPIO,
                                                       CONFIG_EXAMPLE_RX_GPIO);
    config.baud_rate = CONFIG_EXAMPLE_BAUD_RATE;
#if CONFIG_EXAMPLE_TX_ECHO
    config.tx_echo = true;
#endif
    fsts_bus_handle_t bus = NULL;
    ESP_ERROR_CHECK(fsts_bus_new(&config, &bus));

    check_tx_echo(bus);

    uint8_t id = 0;
    esp_err_t err = fsts_ping_broadcast(bus, &id, NULL);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Broadcast ping: exactly one servo, ID %u", id);
    } else if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGI(TAG, "Broadcast ping: more than one servo connected");
    } else {
        ESP_LOGI(TAG, "Broadcast ping: %s", esp_err_to_name(err));
    }

    scan(bus);

#if CONFIG_EXAMPLE_SCAN_ALL_BAUD_RATES
    for (int code = 0; code < FSTS_BAUD_CODE_COUNT; code++) {
        const uint32_t rate = fsts_baud_code_to_rate((fsts_baud_t)code);
        if (rate != (uint32_t)CONFIG_EXAMPLE_BAUD_RATE) {
            ESP_ERROR_CHECK(fsts_bus_set_baud_rate(bus, rate));
            scan(bus);
        }
    }
    ESP_ERROR_CHECK(fsts_bus_set_baud_rate(bus, CONFIG_EXAMPLE_BAUD_RATE));
#endif

    fsts_bus_stats_t stats;
    fsts_bus_get_stats(bus, &stats);
    ESP_LOGI(TAG, "Bus stats: %" PRIu32 " transactions, %" PRIu32 " timeouts, %" PRIu32 " checksum errors, "
             "%" PRIu32 " invalid responses, tx %" PRIu64 " rx %" PRIu64 " bytes",
             stats.transactions, stats.timeouts, stats.checksum_errors, stats.invalid_responses,
             stats.tx_bytes, stats.rx_bytes);
}
