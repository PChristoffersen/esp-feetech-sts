/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Prints a servo's configuration decoded from its EEPROM registers, rewrites
 * one setting persistently (with its current value, so nothing changes) while
 * timing the EEPROM writes, and optionally changes the ID and/or baud rate and
 * restores them afterwards.
 */
#include <inttypes.h>
#include <stdio.h>

#include <esp_check.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "feetech_sts.h"

static const char *TAG = "configure_servo";

#if CONFIG_EXAMPLE_RESTORE
#define IS_RESTORE_ENABLED true
#else
#define IS_RESTORE_ENABLED false
#endif

static void print_eeprom(const uint8_t *e)
{
#define U8(reg) fsts_reg_u8(e, FSTS_EEPROM_START, reg)
#define U16(reg) fsts_reg_u16(e, FSTS_EEPROM_START, reg)
    ESP_LOGI(TAG, "  firmware        %u.%u", U8(FSTS_REG_FIRMWARE_MAJOR), U8(FSTS_REG_FIRMWARE_MINOR));
    ESP_LOGI(TAG, "  model           %u", U16(FSTS_REG_MODEL_L));
    ESP_LOGI(TAG, "  id              %u", U8(FSTS_REG_ID));
    ESP_LOGI(TAG, "  baud            %" PRIu32, fsts_baud_code_to_rate((fsts_baud_t)U8(FSTS_REG_BAUD_RATE)));
    ESP_LOGI(TAG, "  return delay    %u", U8(FSTS_REG_RETURN_DELAY));
    ESP_LOGI(TAG, "  response level  %u", U8(FSTS_REG_RESPONSE_LEVEL));
    ESP_LOGI(TAG, "  angle limits    %u..%u", U16(FSTS_REG_MIN_ANGLE_LIMIT), U16(FSTS_REG_MAX_ANGLE_LIMIT));
    ESP_LOGI(TAG, "  max temperature %u C", U8(FSTS_REG_MAX_TEMPERATURE));
    ESP_LOGI(TAG, "  voltage limits  %.1f..%.1f V", fsts_voltage_to_volts(U8(FSTS_REG_MIN_VOLTAGE)),
             fsts_voltage_to_volts(U8(FSTS_REG_MAX_VOLTAGE)));
    ESP_LOGI(TAG, "  max torque      %u", U16(FSTS_REG_MAX_TORQUE));
    ESP_LOGI(TAG, "  PID             %u/%u/%u", U8(FSTS_REG_P_COEF), U8(FSTS_REG_I_COEF), U8(FSTS_REG_D_COEF));
    ESP_LOGI(TAG, "  position offset %d", fsts_reg_position_offset(e, FSTS_EEPROM_START));
    ESP_LOGI(TAG, "  mode            %u", U8(FSTS_REG_MODE));
#undef U8
#undef U16
}

static esp_err_t timed_persistent_write(fsts_bus_handle_t bus, uint8_t id, uint8_t reg, uint8_t value)
{
    const int64_t t0 = esp_timer_get_time();
    ESP_RETURN_ON_ERROR(fsts_eeprom_unlock(bus, id), TAG, "unlock failed");
    const int64_t t1 = esp_timer_get_time();
    ESP_RETURN_ON_ERROR(fsts_write_u8(bus, id, reg, value), TAG, "write failed");
    const int64_t t2 = esp_timer_get_time();
    ESP_RETURN_ON_ERROR(fsts_eeprom_lock(bus, id), TAG, "lock failed");
    const int64_t t3 = esp_timer_get_time();
    ESP_LOGI(TAG, "EEPROM write round trips: unlock %" PRId64 " us, write %" PRId64 " us, lock %" PRId64 " us",
             t1 - t0, t2 - t1, t3 - t2);
    return ESP_OK;
}

static esp_err_t change_id(fsts_bus_handle_t bus, uint8_t *id, uint8_t new_id)
{
    ESP_LOGI(TAG, "Changing ID %u -> %u", *id, new_id);
    ESP_RETURN_ON_ERROR(fsts_set_id(bus, *id, new_id), TAG, "set id failed");
    *id = new_id;
    ESP_LOGI(TAG, "Servo now answers at ID %u", new_id);
    return ESP_OK;
}

static esp_err_t change_baud(fsts_bus_handle_t bus, uint8_t id, fsts_baud_t code)
{
    ESP_LOGI(TAG, "Changing baud rate to %" PRIu32, fsts_baud_code_to_rate(code));
    ESP_RETURN_ON_ERROR(fsts_set_baud(bus, id, code), TAG, "set baud failed");
    uint32_t found = 0;
    ESP_RETURN_ON_ERROR(fsts_find_baud_rate(bus, id, &found), TAG, "servo not found at any rate");
    ESP_LOGI(TAG, "Servo now answers at %" PRIu32 " baud", found);
    return ESP_OK;
}

static esp_err_t run(fsts_bus_handle_t bus)
{
    uint8_t id = CONFIG_EXAMPLE_SERVO_ID;
    uint8_t eeprom[FSTS_EEPROM_SIZE];
    ESP_RETURN_ON_ERROR(fsts_read(bus, id, FSTS_EEPROM_START, eeprom, sizeof(eeprom), NULL), TAG,
                        "servo %u not answering", id);
    ESP_LOGI(TAG, "Servo %u configuration:", id);
    print_eeprom(eeprom);

    ESP_RETURN_ON_ERROR(timed_persistent_write(bus, id, FSTS_REG_P_COEF,
                                               fsts_reg_u8(eeprom, FSTS_EEPROM_START, FSTS_REG_P_COEF)), TAG,
                        "persistent write failed");

    const uint8_t original_id = id;
    const fsts_baud_t original_baud = (fsts_baud_t)fsts_reg_u8(eeprom, FSTS_EEPROM_START, FSTS_REG_BAUD_RATE);
    const int new_id = CONFIG_EXAMPLE_NEW_ID;
    const int new_baud = CONFIG_EXAMPLE_NEW_BAUD_CODE;

    if (new_id >= 0) {
        ESP_RETURN_ON_ERROR(change_id(bus, &id, (uint8_t)new_id), TAG, "id change failed");
    }
    if (new_baud >= 0) {
        ESP_RETURN_ON_ERROR(change_baud(bus, id, (fsts_baud_t)new_baud), TAG, "baud change failed");
    }

    if (IS_RESTORE_ENABLED && (new_id >= 0 || new_baud >= 0)) {
        ESP_LOGI(TAG, "Restoring");
        if (new_baud >= 0) {
            // The servo now runs at the new rate; talk to it there to change it back
            uint32_t bus_rate = 0;
            ESP_RETURN_ON_ERROR(fsts_bus_get_baud_rate(bus, &bus_rate), TAG, "get baud failed");
            ESP_RETURN_ON_ERROR(fsts_bus_set_baud_rate(bus, fsts_baud_code_to_rate((fsts_baud_t)new_baud)), TAG,
                                "set bus baud failed");
            const esp_err_t err = fsts_set_baud(bus, id, original_baud);
            fsts_bus_set_baud_rate(bus, bus_rate);
            ESP_RETURN_ON_ERROR(err, TAG, "baud restore failed");
            ESP_RETURN_ON_ERROR(fsts_ping(bus, id, NULL), TAG, "servo not answering at original rate");
        }
        if (new_id >= 0) {
            ESP_RETURN_ON_ERROR(change_id(bus, &id, original_id), TAG, "id restore failed");
        }
    }

    ESP_RETURN_ON_ERROR(fsts_read(bus, id, FSTS_EEPROM_START, eeprom, sizeof(eeprom), NULL), TAG, "read failed");
    ESP_LOGI(TAG, "Servo %u configuration now:", id);
    print_eeprom(eeprom);
    return ESP_OK;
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

    const esp_err_t err = run(bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "Done");
    }
}
