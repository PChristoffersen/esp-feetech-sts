/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

/**
 * @file feetech_sts_servo.h
 * @brief Typed helpers for common servo operations.
 *
 * Built only on the public bus API. Values are raw servo units; see the unit
 * conversion helpers in feetech_sts_regs.h.
 *
 * EEPROM setters (mode, limits, offset, PID, ...) write the register only. The
 * value takes effect immediately but is lost at power-off unless written while
 * the EEPROM is unlocked; use fsts_eeprom_write_persistent() or wrap the calls
 * in fsts_eeprom_unlock()/fsts_eeprom_lock() under fsts_bus_lock().
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <esp_err.h>

#include "feetech_sts_bus.h"
#include "feetech_sts_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------
 * Motion
 * -------------------------------------------------------------------------- */

esp_err_t fsts_set_torque(fsts_bus_handle_t bus, uint8_t id, bool enable);

/**
 * Write the goal block: acceleration, position, goal time (0) and speed.
 * position is 0..4095 in position mode; step mode accepts signed values.
 * speed 0 means maximum speed, acc 0 means no ramp.
 */
esp_err_t fsts_set_goal_position(fsts_bus_handle_t bus, uint8_t id, int16_t position, uint16_t speed,
                                 uint8_t acc);
/** Like fsts_set_goal_position() but staged with REG WRITE; execute with fsts_action(). */
esp_err_t fsts_stage_goal_position(fsts_bus_handle_t bus, uint8_t id, int16_t position, uint16_t speed,
                                   uint8_t acc);
/** Goal positions for several servos in one frame. speed and acc may be NULL (0 for all). */
esp_err_t fsts_sync_goal_position(fsts_bus_handle_t bus, const uint8_t *ids, size_t count,
                                  const int16_t *position, const uint16_t *speed, const uint8_t *acc);

/** Speed mode (FSTS_MODE_SPEED): signed goal speed in steps/s. */
esp_err_t fsts_set_goal_speed(fsts_bus_handle_t bus, uint8_t id, int16_t speed, uint8_t acc);
/** acc may be NULL (0 for all). */
esp_err_t fsts_sync_goal_speed(fsts_bus_handle_t bus, const uint8_t *ids, size_t count,
                               const int16_t *speed, const uint8_t *acc);

/** PWM mode (FSTS_MODE_PWM): signed output -1000..1000 (0.1 % duty). */
esp_err_t fsts_set_goal_pwm(fsts_bus_handle_t bus, uint8_t id, int16_t pwm);
esp_err_t fsts_sync_goal_pwm(fsts_bus_handle_t bus, const uint8_t *ids, size_t count, const int16_t *pwm);

/** Operating mode (EEPROM register, see the file comment about persistence). */
esp_err_t fsts_set_mode(fsts_bus_handle_t bus, uint8_t id, fsts_mode_t mode);
esp_err_t fsts_get_mode(fsts_bus_handle_t bus, uint8_t id, fsts_mode_t *mode);

/* --------------------------------------------------------------------------
 * Single-register reads. For several registers read a block with fsts_read()
 * or fsts_sync_read() and decode it with the fsts_reg_*() helpers.
 * -------------------------------------------------------------------------- */

esp_err_t fsts_read_position(fsts_bus_handle_t bus, uint8_t id, int16_t *position);
esp_err_t fsts_read_moving(fsts_bus_handle_t bus, uint8_t id, bool *moving);

/* --------------------------------------------------------------------------
 * Configuration (EEPROM)
 * -------------------------------------------------------------------------- */

typedef struct {
    uint8_t firmware_major;
    uint8_t firmware_minor;
    uint16_t model;       /**< MODEL_L | MODEL_H << 8 */
} fsts_info_t;

esp_err_t fsts_eeprom_unlock(fsts_bus_handle_t bus, uint8_t id);
esp_err_t fsts_eeprom_lock(fsts_bus_handle_t bus, uint8_t id);

/** Unlock, write and lock again while holding the bus. The lock is restored even if the write fails. */
esp_err_t fsts_eeprom_write_persistent(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, const uint8_t *data,
                                       uint8_t len);

/**
 * Change a servo's ID persistently. The servo stops answering for a while
 * (about 30 ms) as it commits the new ID, and its acknowledgement may be late
 * or missing; success is decided by pinging the new ID for up to 250 ms.
 * Fails with ESP_ERR_INVALID_STATE if new_id already answers.
 */
esp_err_t fsts_set_id(fsts_bus_handle_t bus, uint8_t id, uint8_t new_id);

/**
 * Change a servo's baud rate persistently. Success is decided by pinging the
 * servo at the new rate for up to 250 ms; the bus returns to its own rate
 * afterwards.
 */
esp_err_t fsts_set_baud(fsts_bus_handle_t bus, uint8_t id, fsts_baud_t code);

esp_err_t fsts_set_angle_limits(fsts_bus_handle_t bus, uint8_t id, uint16_t min, uint16_t max);
/** Position offset -2047..2047 (bit 11 sign-magnitude). */
esp_err_t fsts_set_position_offset(fsts_bus_handle_t bus, uint8_t id, int16_t offset);
esp_err_t fsts_get_position_offset(fsts_bus_handle_t bus, uint8_t id, int16_t *offset);
/** Maximum torque 0..1000 (0.1 %). */
esp_err_t fsts_set_max_torque(fsts_bus_handle_t bus, uint8_t id, uint16_t torque);
esp_err_t fsts_set_pid(fsts_bus_handle_t bus, uint8_t id, uint8_t p, uint8_t d, uint8_t i);

esp_err_t fsts_read_info(fsts_bus_handle_t bus, uint8_t id, fsts_info_t *info);
/** Read EEPROM registers 0..36 in one READ. */
esp_err_t fsts_read_eeprom(fsts_bus_handle_t bus, uint8_t id, uint8_t regs[FSTS_EEPROM_SIZE]);

/* --------------------------------------------------------------------------
 * Discovery
 * -------------------------------------------------------------------------- */

/** Called for each servo found; return false to stop scanning. */
typedef bool (*fsts_scan_cb_t)(uint8_t id, uint8_t status, void *ctx);

/** Ping every ID in first_id..last_id. Holds the bus for the whole scan. */
esp_err_t fsts_scan(fsts_bus_handle_t bus, uint8_t first_id, uint8_t last_id, fsts_scan_cb_t cb, void *ctx);

/**
 * Find the baud rate a servo answers at by pinging it at every baud code. The
 * bus returns to its own rate afterwards. ESP_ERR_NOT_FOUND if none answers.
 */
esp_err_t fsts_find_baud_rate(fsts_bus_handle_t bus, uint8_t id, uint32_t *baud_rate);

#ifdef __cplusplus
}
#endif
