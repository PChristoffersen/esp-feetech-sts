/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Balancer-style control loop for two servos:
 *
 *   collect split-phase telemetry per servo -> compute -> SYNC WRITE -> start next read
 *
 * Runs a PWM phase (square wave, direction changes every second) and a
 * position phase (sine wave around the start position) and reports loop
 * timing, read failures and the measured speed direction once per second.
 */
#include <inttypes.h>
#include <math.h>
#include <stdio.h>

#include <esp_check.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "feetech_sts.h"

static const char *TAG = "sync_control";

#define NUM_SERVOS 2
static const uint8_t SERVO_IDS[NUM_SERVOS] = { CONFIG_EXAMPLE_SERVO_ID_1, CONFIG_EXAMPLE_SERVO_ID_2 };

/* Telemetry block: present position (56) through present current (69..70) */
#define TELEMETRY_START FSTS_REG_PRESENT_POSITION
#define TELEMETRY_SIZE  (FSTS_REG_PRESENT_CURRENT + 2 - TELEMETRY_START)

typedef enum { PHASE_PWM, PHASE_POSITION } phase_t;

typedef struct {
    uint32_t cycles;
    uint32_t read_failures[NUM_SERVOS];
    int64_t finish_us_max;
    int64_t finish_us_sum;
    int64_t cycle_us_max;
    int32_t speed_sum[NUM_SERVOS];
    int16_t command[NUM_SERVOS];
} loop_stats_t;

static void report(phase_t phase, const loop_stats_t *s)
{
    ESP_LOGI(TAG, "%s: %" PRIu32 " cycles, finish avg %" PRId64 " us max %" PRId64 " us, cycle max %" PRId64
             " us, read failures %" PRIu32 "/%" PRIu32,
             phase == PHASE_PWM ? "pwm" : "position", s->cycles,
             s->cycles ? s->finish_us_sum / s->cycles : 0, s->finish_us_max, s->cycle_us_max,
             s->read_failures[0], s->read_failures[1]);
    for (int i = 0; i < NUM_SERVOS; i++) {
        ESP_LOGI(TAG, "  servo %u: command %5d  avg speed %6" PRId32, SERVO_IDS[i], s->command[i],
                 s->cycles ? s->speed_sum[i] / (int32_t)s->cycles : 0);
    }
}

static esp_err_t run_phase(fsts_bus_handle_t bus, phase_t phase, const int16_t *start_position)
{
    const TickType_t period = configTICK_RATE_HZ / CONFIG_EXAMPLE_LOOP_HZ > 0 ?
                              configTICK_RATE_HZ / CONFIG_EXAMPLE_LOOP_HZ : 1;
    const uint32_t total_cycles = CONFIG_EXAMPLE_RUN_SECONDS * CONFIG_EXAMPLE_LOOP_HZ;
    uint8_t telemetry[TELEMETRY_SIZE];
    fsts_sync_read_txn_t txn;
    loop_stats_t stats = { 0 };

    const int64_t phase_start = esp_timer_get_time();
    ESP_RETURN_ON_ERROR(fsts_sync_read_start(bus, TELEMETRY_START, TELEMETRY_SIZE, SERVO_IDS, NUM_SERVOS, &txn),
                        TAG, "start failed");
    TickType_t wake = xTaskGetTickCount();
    for (uint32_t cycle = 0; cycle < total_cycles; cycle++) {
        xTaskDelayUntil(&wake, period);
        const int64_t t0 = esp_timer_get_time();

        // Telemetry requested at the end of the previous cycle, one servo at a time as the replies arrive
        for (int n = 0; n < NUM_SERVOS; n++) {
            size_t i;
            const esp_err_t err = fsts_sync_read_next(bus, &txn, &i, telemetry, NULL);
            if (i == SIZE_MAX) {
                fsts_sync_read_abort(bus, &txn);
                return err;
            }
            if (err == ESP_OK) {
                stats.speed_sum[i] += fsts_reg_present_speed(telemetry, TELEMETRY_START);
            } else {
                stats.read_failures[i]++;
            }
        }
        ESP_RETURN_ON_ERROR(fsts_sync_read_finish(bus, &txn, NULL, NULL, NULL), TAG, "finish failed");
        const int64_t t1 = esp_timer_get_time();

        // Compute and send the next command for both servos in one frame
        const float t = (float)(t0 - phase_start) / 1e6f;
        int16_t command[NUM_SERVOS];
        if (phase == PHASE_PWM) {
            const int16_t pwm = ((int)t % 2 == 0) ? CONFIG_EXAMPLE_PWM_AMPLITUDE : -CONFIG_EXAMPLE_PWM_AMPLITUDE;
            command[0] = pwm;
            command[1] = (int16_t)-pwm;
            ESP_RETURN_ON_ERROR(fsts_sync_goal_pwm(bus, SERVO_IDS, NUM_SERVOS, command), TAG, "pwm failed");
        } else {
            const float offset = CONFIG_EXAMPLE_POSITION_AMPLITUDE * sinf(2.0f * (float)M_PI * 0.5f * t);
            for (int i = 0; i < NUM_SERVOS; i++) {
                const int32_t goal = start_position[i] + (int32_t)(i == 0 ? offset : -offset);
                command[i] = (int16_t)(goal < 0 ? 0 : goal >= FSTS_POSITION_STEPS ? FSTS_POSITION_STEPS - 1 : goal);
            }
            ESP_RETURN_ON_ERROR(fsts_sync_goal_position(bus, SERVO_IDS, NUM_SERVOS, command, NULL, NULL), TAG,
                                "position failed");
        }

        // Request telemetry; the replies arrive while the next cycle waits
        ESP_RETURN_ON_ERROR(fsts_sync_read_start(bus, TELEMETRY_START, TELEMETRY_SIZE, SERVO_IDS, NUM_SERVOS,
                                                 &txn), TAG, "start failed");
        const int64_t t3 = esp_timer_get_time();

        stats.cycles++;
        stats.finish_us_sum += t1 - t0;
        stats.finish_us_max = t1 - t0 > stats.finish_us_max ? t1 - t0 : stats.finish_us_max;
        stats.cycle_us_max = t3 - t0 > stats.cycle_us_max ? t3 - t0 : stats.cycle_us_max;
        stats.command[0] = command[0];
        stats.command[1] = command[1];
        if (stats.cycles == CONFIG_EXAMPLE_LOOP_HZ / 2) {
            // Report mid-way through each one-second command period
            report(phase, &stats);
        }
        if ((cycle + 1) % CONFIG_EXAMPLE_LOOP_HZ == 0) {
            stats = (loop_stats_t) { 0 };
        }
    }
    return fsts_sync_read_abort(bus, &txn);
}

static esp_err_t run(fsts_bus_handle_t bus, fsts_mode_t *original_mode)
{
    int16_t start_position[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++) {
        ESP_RETURN_ON_ERROR(fsts_get_mode(bus, SERVO_IDS[i], &original_mode[i]), TAG, "servo %u not answering",
                            SERVO_IDS[i]);
        ESP_RETURN_ON_ERROR(fsts_read_position(bus, SERVO_IDS[i], &start_position[i]), TAG, "read failed");
    }

    // Mode writes take effect at once and are not saved while the EEPROM is locked
    ESP_LOGI(TAG, "PWM phase at %d Hz", CONFIG_EXAMPLE_LOOP_HZ);
    for (int i = 0; i < NUM_SERVOS; i++) {
        ESP_RETURN_ON_ERROR(fsts_set_goal_pwm(bus, SERVO_IDS[i], 0), TAG, "pwm failed");
        ESP_RETURN_ON_ERROR(fsts_set_mode(bus, SERVO_IDS[i], FSTS_MODE_PWM), TAG, "mode failed");
        ESP_RETURN_ON_ERROR(fsts_set_torque(bus, SERVO_IDS[i], true), TAG, "torque failed");
    }
    ESP_RETURN_ON_ERROR(run_phase(bus, PHASE_PWM, start_position), TAG, "pwm phase failed");
    const int16_t zero[NUM_SERVOS] = { 0 };
    ESP_RETURN_ON_ERROR(fsts_sync_goal_pwm(bus, SERVO_IDS, NUM_SERVOS, zero), TAG, "pwm failed");
    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "Position phase at %d Hz", CONFIG_EXAMPLE_LOOP_HZ);
    for (int i = 0; i < NUM_SERVOS; i++) {
        ESP_RETURN_ON_ERROR(fsts_read_position(bus, SERVO_IDS[i], &start_position[i]), TAG, "read failed");
        ESP_RETURN_ON_ERROR(fsts_set_goal_position(bus, SERVO_IDS[i], start_position[i], 0, 0), TAG, "goal failed");
        ESP_RETURN_ON_ERROR(fsts_set_mode(bus, SERVO_IDS[i], FSTS_MODE_POSITION), TAG, "mode failed");
    }
    return run_phase(bus, PHASE_POSITION, start_position);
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

    fsts_mode_t original_mode[NUM_SERVOS] = { FSTS_MODE_POSITION, FSTS_MODE_POSITION };
    const esp_err_t err = run(bus, original_mode);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed: %s", esp_err_to_name(err));
    }

    for (int i = 0; i < NUM_SERVOS; i++) {
        fsts_set_torque(bus, SERVO_IDS[i], false);
        fsts_set_goal_pwm(bus, SERVO_IDS[i], 0);
        fsts_set_mode(bus, SERVO_IDS[i], original_mode[i]);
    }

    fsts_bus_stats_t stats;
    fsts_bus_get_stats(bus, &stats);
    ESP_LOGI(TAG, "Bus stats: %" PRIu32 " transactions, %" PRIu32 " timeouts, %" PRIu32 " checksum errors, %"
             PRIu32 " invalid responses", stats.transactions, stats.timeouts, stats.checksum_errors,
             stats.invalid_responses);
}
