/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Moves one servo through a few positions and prints its state while it
 * moves, decoded from the RAM register block. Finishes with a staged move
 * (REG WRITE + ACTION) and switches torque off.
 */
#include <inttypes.h>
#include <stdio.h>

#include <esp_check.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "feetech_sts.h"

static const char *TAG = "position_control";

#define SERVO_ID    CONFIG_EXAMPLE_SERVO_ID
#define MOVE_SPEED  1500    /* steps/s */
#define MOVE_ACC    50
#define MOVE_TIMEOUT_MS 4000

static void log_state(const uint8_t *ram, int64_t elapsed_ms)
{
    ESP_LOGI(TAG, "%5" PRId64 " ms  pos %4d  speed %5d  load %5.1f %%  current %6.1f mA  moving %u",
             elapsed_ms,
             fsts_reg_present_position(ram, FSTS_RAM_START),
             fsts_reg_present_speed(ram, FSTS_RAM_START),
             fsts_load_to_percent(fsts_reg_present_load(ram, FSTS_RAM_START)),
             fsts_current_to_ma(fsts_reg_present_current(ram, FSTS_RAM_START)),
             fsts_reg_u8(ram, FSTS_RAM_START, FSTS_REG_MOVING));
}

/* Poll the RAM block until the servo stops moving. */
static esp_err_t wait_until_stopped(fsts_bus_handle_t bus)
{
    const int64_t start = esp_timer_get_time();
    uint8_t ram[FSTS_RAM_SIZE];
    bool started = false;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(100));
        ESP_RETURN_ON_ERROR(fsts_read(bus, SERVO_ID, FSTS_RAM_START, ram, sizeof(ram), NULL), TAG, "read failed");
        const int64_t elapsed_ms = (esp_timer_get_time() - start) / 1000;
        log_state(ram, elapsed_ms);
        const bool moving = fsts_reg_u8(ram, FSTS_RAM_START, FSTS_REG_MOVING) != 0;
        started |= moving;
        if ((started && !moving) || elapsed_ms > MOVE_TIMEOUT_MS) {
            return ESP_OK;
        }
    }
}

static esp_err_t move_to(fsts_bus_handle_t bus, int16_t position)
{
    ESP_LOGI(TAG, "Moving to %d", position);
    ESP_RETURN_ON_ERROR(fsts_set_goal_position(bus, SERVO_ID, position, MOVE_SPEED, MOVE_ACC), TAG, "goal failed");
    return wait_until_stopped(bus);
}

static esp_err_t run(fsts_bus_handle_t bus)
{
    fsts_mode_t mode;
    ESP_RETURN_ON_ERROR(fsts_get_mode(bus, SERVO_ID, &mode), TAG, "servo %d not answering", SERVO_ID);
    if (mode != FSTS_MODE_POSITION) {
        ESP_LOGW(TAG, "Servo is in mode %d; switching to position mode until power-off", mode);
        ESP_RETURN_ON_ERROR(fsts_set_mode(bus, SERVO_ID, FSTS_MODE_POSITION), TAG, "set mode failed");
    }

    int16_t start_position;
    ESP_RETURN_ON_ERROR(fsts_read_position(bus, SERVO_ID, &start_position), TAG, "read failed");
    ESP_LOGI(TAG, "Servo %d at %d (%.1f deg)", SERVO_ID, start_position, fsts_steps_to_degrees(start_position));

    // Hold the current position before enabling torque so the servo does not jump
    ESP_RETURN_ON_ERROR(fsts_set_goal_position(bus, SERVO_ID, start_position, MOVE_SPEED, MOVE_ACC), TAG,
                        "goal failed");
    ESP_RETURN_ON_ERROR(fsts_set_torque(bus, SERVO_ID, true), TAG, "torque failed");

    static const int16_t positions[] = { 2048, 1024, 3072, 2048 };
    for (size_t i = 0; i < sizeof(positions) / sizeof(positions[0]); i++) {
        ESP_RETURN_ON_ERROR(move_to(bus, positions[i]), TAG, "move failed");
    }

    ESP_LOGI(TAG, "Staged move back to %d, executed with ACTION", start_position);
    ESP_RETURN_ON_ERROR(fsts_stage_goal_position(bus, SERVO_ID, start_position, MOVE_SPEED, MOVE_ACC), TAG,
                        "stage failed");
    vTaskDelay(pdMS_TO_TICKS(500));   // Staged goal must not move the servo yet
    ESP_RETURN_ON_ERROR(fsts_action(bus, FSTS_BROADCAST_ID), TAG, "action failed");
    ESP_RETURN_ON_ERROR(wait_until_stopped(bus), TAG, "move failed");

    return fsts_set_torque(bus, SERVO_ID, false);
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
        fsts_set_torque(bus, SERVO_ID, false);
    } else {
        ESP_LOGI(TAG, "Done");
    }
}
