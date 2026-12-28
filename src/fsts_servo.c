/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include <inttypes.h>

#include <esp_check.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "feetech_sts_servo.h"

static const char *TAG = "fsts_servo";

/* Goal registers 41..47: acceleration, goal position, goal time, goal speed */
#define FSTS_GOAL_BLOCK_START FSTS_REG_ACCELERATION
#define FSTS_GOAL_BLOCK_SIZE  7

/* Goal block: acceleration, position, goal time, speed */
static void fill_goal_block(uint8_t *block, uint8_t acc, uint16_t position, uint16_t speed)
{
    block[0] = acc;
    fsts_put_u16(&block[1], position);
    fsts_put_u16(&block[3], 0);
    fsts_put_u16(&block[5], speed);
}

/*
 * After an ID (or baud) change the servo stops answering while it commits the
 * change to flash; about 30 ms was measured for an ID change.
 */
#define COMMIT_TIMEOUT_US (250 * 1000)

static esp_err_t ping_until_answer(fsts_bus_handle_t bus, uint8_t id)
{
    const int64_t deadline = esp_timer_get_time() + COMMIT_TIMEOUT_US;
    esp_err_t err;
    do {
        err = fsts_ping(bus, id, NULL);
    } while (err != ESP_OK && esp_timer_get_time() < deadline);
    return err;
}

/* Write errors that are expected while a servo switches ID or baud rate */
static bool is_reply_lost(esp_err_t err)
{
    return err == ESP_OK || err == ESP_ERR_TIMEOUT || err == ESP_ERR_INVALID_RESPONSE ||
           err == ESP_ERR_INVALID_CRC;
}

/* --------------------------------------------------------------------------
 * Motion
 * -------------------------------------------------------------------------- */

esp_err_t fsts_set_torque(fsts_bus_handle_t bus, uint8_t id, bool enable)
{
    return fsts_write_u8(bus, id, FSTS_REG_TORQUE_ENABLE, enable ? 1 : 0);
}

esp_err_t fsts_set_goal_position(fsts_bus_handle_t bus, uint8_t id, int16_t position, uint16_t speed,
                                 uint8_t acc)
{
    uint8_t block[FSTS_GOAL_BLOCK_SIZE];
    fill_goal_block(block, acc, fsts_encode_sm(position, FSTS_POSITION_SIGN_BIT), speed);
    return fsts_write(bus, id, FSTS_GOAL_BLOCK_START, block, sizeof(block), NULL);
}

esp_err_t fsts_stage_goal_position(fsts_bus_handle_t bus, uint8_t id, int16_t position, uint16_t speed,
                                   uint8_t acc)
{
    uint8_t block[FSTS_GOAL_BLOCK_SIZE];
    fill_goal_block(block, acc, fsts_encode_sm(position, FSTS_POSITION_SIGN_BIT), speed);
    return fsts_reg_write(bus, id, FSTS_GOAL_BLOCK_START, block, sizeof(block), NULL);
}

/* Largest sync write of the goal block: 2 + n * 8 <= 253 */
#define MAX_SYNC_GOAL_SERVOS 31

esp_err_t fsts_sync_goal_position(fsts_bus_handle_t bus, const uint8_t *ids, size_t count,
                                  const int16_t *position, const uint16_t *speed, const uint8_t *acc)
{
    ESP_RETURN_ON_FALSE(ids && position && count > 0, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_FALSE(count <= MAX_SYNC_GOAL_SERVOS, ESP_ERR_INVALID_SIZE, TAG, "too many servos");
    uint8_t data[MAX_SYNC_GOAL_SERVOS * FSTS_GOAL_BLOCK_SIZE];
    for (size_t i = 0; i < count; i++) {
        fill_goal_block(&data[i * FSTS_GOAL_BLOCK_SIZE], acc ? acc[i] : 0,
                        fsts_encode_sm(position[i], FSTS_POSITION_SIGN_BIT), speed ? speed[i] : 0);
    }
    return fsts_sync_write(bus, FSTS_GOAL_BLOCK_START, FSTS_GOAL_BLOCK_SIZE, ids, count, data);
}

esp_err_t fsts_set_goal_speed(fsts_bus_handle_t bus, uint8_t id, int16_t speed, uint8_t acc)
{
    uint8_t block[FSTS_GOAL_BLOCK_SIZE];
    fill_goal_block(block, acc, 0, fsts_encode_sm(speed, FSTS_SPEED_SIGN_BIT));
    return fsts_write(bus, id, FSTS_GOAL_BLOCK_START, block, sizeof(block), NULL);
}

esp_err_t fsts_sync_goal_speed(fsts_bus_handle_t bus, const uint8_t *ids, size_t count,
                               const int16_t *speed, const uint8_t *acc)
{
    ESP_RETURN_ON_FALSE(ids && speed && count > 0, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_FALSE(count <= MAX_SYNC_GOAL_SERVOS, ESP_ERR_INVALID_SIZE, TAG, "too many servos");
    uint8_t data[MAX_SYNC_GOAL_SERVOS * FSTS_GOAL_BLOCK_SIZE];
    for (size_t i = 0; i < count; i++) {
        fill_goal_block(&data[i * FSTS_GOAL_BLOCK_SIZE], acc ? acc[i] : 0, 0,
                        fsts_encode_sm(speed[i], FSTS_SPEED_SIGN_BIT));
    }
    return fsts_sync_write(bus, FSTS_GOAL_BLOCK_START, FSTS_GOAL_BLOCK_SIZE, ids, count, data);
}

static uint16_t encode_pwm(int16_t pwm)
{
    if (pwm > FSTS_MAX_PWM) {
        pwm = FSTS_MAX_PWM;
    } else if (pwm < -FSTS_MAX_PWM) {
        pwm = -FSTS_MAX_PWM;
    }
    return fsts_encode_sm(pwm, FSTS_PWM_SIGN_BIT);
}

esp_err_t fsts_set_goal_pwm(fsts_bus_handle_t bus, uint8_t id, int16_t pwm)
{
    return fsts_write_u16(bus, id, FSTS_REG_GOAL_PWM, encode_pwm(pwm));
}

/* Largest sync write of a 2-byte register: 2 + n * 3 <= 253 */
#define MAX_SYNC_U16_SERVOS 83

esp_err_t fsts_sync_goal_pwm(fsts_bus_handle_t bus, const uint8_t *ids, size_t count, const int16_t *pwm)
{
    ESP_RETURN_ON_FALSE(ids && pwm && count > 0, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_FALSE(count <= MAX_SYNC_U16_SERVOS, ESP_ERR_INVALID_SIZE, TAG, "too many servos");
    uint8_t data[MAX_SYNC_U16_SERVOS * 2];
    for (size_t i = 0; i < count; i++) {
        fsts_put_u16(&data[i * 2], encode_pwm(pwm[i]));
    }
    return fsts_sync_write(bus, FSTS_REG_GOAL_PWM, 2, ids, count, data);
}

esp_err_t fsts_set_mode(fsts_bus_handle_t bus, uint8_t id, fsts_mode_t mode)
{
    ESP_RETURN_ON_FALSE((unsigned)mode <= FSTS_MODE_STEP, ESP_ERR_INVALID_ARG, TAG, "invalid mode");
    return fsts_write_u8(bus, id, FSTS_REG_MODE, (uint8_t)mode);
}

esp_err_t fsts_get_mode(fsts_bus_handle_t bus, uint8_t id, fsts_mode_t *mode)
{
    ESP_RETURN_ON_FALSE(mode, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    uint8_t value;
    ESP_RETURN_ON_ERROR(fsts_read_u8(bus, id, FSTS_REG_MODE, &value), TAG, "read failed");
    *mode = (fsts_mode_t)value;
    return ESP_OK;
}

/* --------------------------------------------------------------------------
 * Single-register reads
 * -------------------------------------------------------------------------- */

esp_err_t fsts_read_position(fsts_bus_handle_t bus, uint8_t id, int16_t *position)
{
    ESP_RETURN_ON_FALSE(position, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    uint8_t raw[2];
    ESP_RETURN_ON_ERROR(fsts_read(bus, id, FSTS_REG_PRESENT_POSITION, raw, sizeof(raw), NULL), TAG, "read failed");
    *position = fsts_reg_present_position(raw, FSTS_REG_PRESENT_POSITION);
    return ESP_OK;
}

esp_err_t fsts_read_moving(fsts_bus_handle_t bus, uint8_t id, bool *moving)
{
    ESP_RETURN_ON_FALSE(moving, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    uint8_t value;
    ESP_RETURN_ON_ERROR(fsts_read_u8(bus, id, FSTS_REG_MOVING, &value), TAG, "read failed");
    *moving = value != 0;
    return ESP_OK;
}

/* --------------------------------------------------------------------------
 * Configuration
 * -------------------------------------------------------------------------- */

esp_err_t fsts_eeprom_unlock(fsts_bus_handle_t bus, uint8_t id)
{
    return fsts_write_u8(bus, id, FSTS_REG_LOCK, 0);
}

esp_err_t fsts_eeprom_lock(fsts_bus_handle_t bus, uint8_t id)
{
    return fsts_write_u8(bus, id, FSTS_REG_LOCK, 1);
}

esp_err_t fsts_eeprom_write_persistent(fsts_bus_handle_t bus, uint8_t id, uint8_t addr, const uint8_t *data,
                                       uint8_t len)
{
    ESP_RETURN_ON_ERROR(fsts_bus_lock(bus, portMAX_DELAY), TAG, "lock failed");
    esp_err_t err = fsts_eeprom_unlock(bus, id);
    if (err == ESP_OK) {
        err = fsts_write(bus, id, addr, data, len, NULL);
        const esp_err_t lock_err = fsts_eeprom_lock(bus, id);
        if (err == ESP_OK) {
            err = lock_err;
        }
    }
    fsts_bus_unlock(bus);
    return err;
}

esp_err_t fsts_set_id(fsts_bus_handle_t bus, uint8_t id, uint8_t new_id)
{
    ESP_RETURN_ON_FALSE(id <= FSTS_MAX_ID && new_id <= FSTS_MAX_ID, ESP_ERR_INVALID_ARG, TAG, "invalid id");
    if (id == new_id) {
        return fsts_ping(bus, id, NULL);
    }
    ESP_RETURN_ON_ERROR(fsts_bus_lock(bus, portMAX_DELAY), TAG, "lock failed");
    esp_err_t ret = ESP_OK;
    if (fsts_ping(bus, new_id, NULL) == ESP_OK) {
        ESP_LOGW(TAG, "ID %u is already in use", new_id);
        ret = ESP_ERR_INVALID_STATE;
        goto out;
    }
    ESP_GOTO_ON_ERROR(fsts_eeprom_unlock(bus, id), out, TAG, "unlock failed");
    // The acknowledgement may come from the new ID or be lost
    ret = fsts_write_u8(bus, id, FSTS_REG_ID, new_id);
    if (!is_reply_lost(ret)) {
        fsts_eeprom_lock(bus, id);
        goto out;
    }
    ret = ping_until_answer(bus, new_id);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "servo did not answer at new ID %u", new_id);
        fsts_eeprom_lock(bus, id);
        goto out;
    }
    ret = fsts_eeprom_lock(bus, new_id);
out:
    fsts_bus_unlock(bus);
    return ret;
}

esp_err_t fsts_set_baud(fsts_bus_handle_t bus, uint8_t id, fsts_baud_t code)
{
    const uint32_t new_rate = fsts_baud_code_to_rate(code);
    ESP_RETURN_ON_FALSE(new_rate > 0 && id <= FSTS_MAX_ID, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_ERROR(fsts_bus_lock(bus, portMAX_DELAY), TAG, "lock failed");
    uint32_t bus_rate = 0;
    esp_err_t ret = fsts_bus_get_baud_rate(bus, &bus_rate);
    ESP_GOTO_ON_ERROR(ret, out, TAG, "get baud failed");
    ESP_GOTO_ON_ERROR(fsts_eeprom_unlock(bus, id), out, TAG, "unlock failed");
    // The acknowledgement is sent at the new rate and may be garbled or lost
    ret = fsts_write_u8(bus, id, FSTS_REG_BAUD_RATE, (uint8_t)code);
    if (!is_reply_lost(ret)) {
        fsts_eeprom_lock(bus, id);
        goto out;
    }
    ESP_GOTO_ON_ERROR(fsts_bus_set_baud_rate(bus, new_rate), restore, TAG, "set baud failed");
    ret = ping_until_answer(bus, id);
    if (ret == ESP_OK) {
        ret = fsts_eeprom_lock(bus, id);
    } else {
        ESP_LOGW(TAG, "servo %u did not answer at %" PRIu32 " baud", id, new_rate);
    }
restore:
    {
        const esp_err_t restore_err = fsts_bus_set_baud_rate(bus, bus_rate);
        if (ret == ESP_OK) {
            ret = restore_err;
        } else if (new_rate != bus_rate) {
            // Change did not take; relock at the old rate
            fsts_eeprom_lock(bus, id);
        }
    }
out:
    fsts_bus_unlock(bus);
    return ret;
}

esp_err_t fsts_set_angle_limits(fsts_bus_handle_t bus, uint8_t id, uint16_t min, uint16_t max)
{
    ESP_RETURN_ON_FALSE(min <= max && max < FSTS_POSITION_STEPS, ESP_ERR_INVALID_ARG, TAG, "invalid limits");
    uint8_t data[4];
    fsts_put_u16(&data[0], min);
    fsts_put_u16(&data[2], max);
    return fsts_write(bus, id, FSTS_REG_MIN_ANGLE_LIMIT, data, sizeof(data), NULL);
}

esp_err_t fsts_set_position_offset(fsts_bus_handle_t bus, uint8_t id, int16_t offset)
{
    ESP_RETURN_ON_FALSE(offset >= -FSTS_MAX_POSITION_OFFSET && offset <= FSTS_MAX_POSITION_OFFSET,
                        ESP_ERR_INVALID_ARG, TAG, "offset out of range");
    return fsts_write_u16(bus, id, FSTS_REG_POSITION_OFFSET, fsts_encode_sm(offset, FSTS_OFFSET_SIGN_BIT));
}

esp_err_t fsts_get_position_offset(fsts_bus_handle_t bus, uint8_t id, int16_t *offset)
{
    ESP_RETURN_ON_FALSE(offset, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    uint8_t raw[2];
    ESP_RETURN_ON_ERROR(fsts_read(bus, id, FSTS_REG_POSITION_OFFSET, raw, sizeof(raw), NULL), TAG, "read failed");
    *offset = fsts_reg_position_offset(raw, FSTS_REG_POSITION_OFFSET);
    return ESP_OK;
}

esp_err_t fsts_set_max_torque(fsts_bus_handle_t bus, uint8_t id, uint16_t torque)
{
    ESP_RETURN_ON_FALSE(torque <= FSTS_MAX_TORQUE_VALUE, ESP_ERR_INVALID_ARG, TAG, "torque out of range");
    return fsts_write_u16(bus, id, FSTS_REG_MAX_TORQUE, torque);
}

esp_err_t fsts_set_pid(fsts_bus_handle_t bus, uint8_t id, uint8_t p, uint8_t d, uint8_t i)
{
    const uint8_t data[3] = { p, d, i };
    return fsts_write(bus, id, FSTS_REG_P_COEF, data, sizeof(data), NULL);
}

esp_err_t fsts_read_info(fsts_bus_handle_t bus, uint8_t id, fsts_info_t *info)
{
    ESP_RETURN_ON_FALSE(info, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    uint8_t regs[FSTS_REG_MODEL_H + 1];
    ESP_RETURN_ON_ERROR(fsts_read(bus, id, 0, regs, sizeof(regs), NULL), TAG, "read failed");
    info->firmware_major = regs[FSTS_REG_FIRMWARE_MAJOR];
    info->firmware_minor = regs[FSTS_REG_FIRMWARE_MINOR];
    info->model = fsts_get_u16(&regs[FSTS_REG_MODEL_L]);
    return ESP_OK;
}

esp_err_t fsts_read_eeprom(fsts_bus_handle_t bus, uint8_t id, uint8_t regs[FSTS_EEPROM_SIZE])
{
    return fsts_read(bus, id, FSTS_EEPROM_START, regs, FSTS_EEPROM_SIZE, NULL);
}

/* --------------------------------------------------------------------------
 * Discovery
 * -------------------------------------------------------------------------- */

esp_err_t fsts_scan(fsts_bus_handle_t bus, uint8_t first_id, uint8_t last_id, fsts_scan_cb_t cb, void *ctx)
{
    ESP_RETURN_ON_FALSE(cb && first_id <= last_id && last_id <= FSTS_MAX_ID, ESP_ERR_INVALID_ARG, TAG,
                        "invalid argument");
    ESP_RETURN_ON_ERROR(fsts_bus_lock(bus, portMAX_DELAY), TAG, "lock failed");
    esp_err_t err = ESP_OK;
    for (unsigned id = first_id; id <= last_id; id++) {
        uint8_t status = 0;
        err = fsts_ping(bus, (uint8_t)id, &status);
        if (err == ESP_OK) {
            if (!cb((uint8_t)id, status, ctx)) {
                break;
            }
        } else if (err == ESP_ERR_INVALID_STATE || err == ESP_ERR_INVALID_ARG) {
            break;
        }
        err = ESP_OK;
    }
    fsts_bus_unlock(bus);
    return err;
}

esp_err_t fsts_find_baud_rate(fsts_bus_handle_t bus, uint8_t id, uint32_t *baud_rate)
{
    ESP_RETURN_ON_FALSE(baud_rate && id <= FSTS_MAX_ID, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_ERROR(fsts_bus_lock(bus, portMAX_DELAY), TAG, "lock failed");
    uint32_t bus_rate = 0;
    esp_err_t err = fsts_bus_get_baud_rate(bus, &bus_rate);
    if (err == ESP_OK) {
        err = ESP_ERR_NOT_FOUND;
        for (int code = 0; code < FSTS_BAUD_CODE_COUNT; code++) {
            const uint32_t rate = fsts_baud_code_to_rate((fsts_baud_t)code);
            if (fsts_bus_set_baud_rate(bus, rate) != ESP_OK) {
                continue;
            }
            if (fsts_ping(bus, id, NULL) == ESP_OK) {
                *baud_rate = rate;
                err = ESP_OK;
                break;
            }
        }
        const esp_err_t restore_err = fsts_bus_set_baud_rate(bus, bus_rate);
        if (err == ESP_OK) {
            err = restore_err;
        }
    }
    fsts_bus_unlock(bus);
    return err;
}
