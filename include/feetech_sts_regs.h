/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

/**
 * @file feetech_sts_regs.h
 * @brief Feetech STS register map, protocol constants and value encoding helpers.
 *
 * Multi-byte registers are little-endian. Signed registers use sign-magnitude
 * encoding with the sign bit given by the matching FSTS_*_SIGN_BIT constant.
 *
 * Some register meanings differ between sources; those are marked "unverified".
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------
 * Protocol constants
 * -------------------------------------------------------------------------- */

#define FSTS_BROADCAST_ID           0xFE
/** Valid servo IDs are FSTS_MIN_ID..FSTS_MAX_ID; FSTS_BROADCAST_ID addresses all servos. */
#define FSTS_MIN_ID                 0
#define FSTS_MAX_ID                 253

#define FSTS_INST_PING              0x01
#define FSTS_INST_READ              0x02
#define FSTS_INST_WRITE             0x03
#define FSTS_INST_REG_WRITE         0x04
#define FSTS_INST_ACTION            0x05
#define FSTS_INST_SYNC_READ         0x82
#define FSTS_INST_SYNC_WRITE        0x83

/** Frame overhead: FF FF ID LEN INST/STATUS ... CHECKSUM */
#define FSTS_FRAME_OVERHEAD         6
/** Largest possible frame (LEN byte is at most 255). */
#define FSTS_FRAME_MAX_SIZE         (4 + 255)
/** Largest number of parameter bytes in one frame. */
#define FSTS_FRAME_MAX_PARAMS       253

/* --------------------------------------------------------------------------
 * EEPROM registers (persist across power cycles when written unlocked)
 * -------------------------------------------------------------------------- */

#define FSTS_REG_FIRMWARE_MAJOR     0
#define FSTS_REG_FIRMWARE_MINOR     1
/** Model number; some documents call these "servo major/minor version". */
#define FSTS_REG_MODEL_L            3
#define FSTS_REG_MODEL_H            4
#define FSTS_REG_ID                 5
#define FSTS_REG_BAUD_RATE          6
/** Return delay. Unverified: documented both as delay (2 us units) and as reserved. */
#define FSTS_REG_RETURN_DELAY       7
/** Response level. Unverified: meaning of values 0/1/2 differs between sources. */
#define FSTS_REG_RESPONSE_LEVEL     8
#define FSTS_REG_MIN_ANGLE_LIMIT    9   /* 2 bytes */
#define FSTS_REG_MAX_ANGLE_LIMIT    11  /* 2 bytes */
#define FSTS_REG_MAX_TEMPERATURE    13
#define FSTS_REG_MAX_VOLTAGE        14
#define FSTS_REG_MIN_VOLTAGE        15
#define FSTS_REG_MAX_TORQUE         16  /* 2 bytes, 0..1000 */
#define FSTS_REG_PHASE              18
#define FSTS_REG_UNLOAD_CONDITION   19
#define FSTS_REG_LED_ALARM          20
#define FSTS_REG_P_COEF             21
#define FSTS_REG_D_COEF             22
#define FSTS_REG_I_COEF             23
/** Minimum startup force. Unverified: documented as both 1 and 2 bytes. */
#define FSTS_REG_MIN_STARTUP_FORCE  24
#define FSTS_REG_CW_DEAD_ZONE       26
#define FSTS_REG_CCW_DEAD_ZONE      27
#define FSTS_REG_PROTECTION_CURRENT 28  /* 2 bytes */
#define FSTS_REG_ANGULAR_RESOLUTION 30
/** Position offset, 2 bytes, sign-magnitude with FSTS_OFFSET_SIGN_BIT. */
#define FSTS_REG_POSITION_OFFSET    31
#define FSTS_REG_MODE               33
#define FSTS_REG_PROTECTION_TORQUE  34
#define FSTS_REG_PROTECTION_TIME    35
#define FSTS_REG_OVERLOAD_TORQUE    36

/* --------------------------------------------------------------------------
 * RAM registers (volatile)
 * -------------------------------------------------------------------------- */

#define FSTS_REG_TORQUE_ENABLE      40
#define FSTS_REG_ACCELERATION       41
#define FSTS_REG_GOAL_POSITION      42  /* 2 bytes */
/** Goal time in position mode; PWM output in PWM mode (FSTS_MODE_PWM). */
#define FSTS_REG_GOAL_TIME          44  /* 2 bytes */
#define FSTS_REG_GOAL_PWM           44  /* 2 bytes */
#define FSTS_REG_GOAL_SPEED         46  /* 2 bytes */
#define FSTS_REG_TORQUE_LIMIT       48  /* 2 bytes */
#define FSTS_REG_LOCK               55
#define FSTS_REG_PRESENT_POSITION   56  /* 2 bytes */
#define FSTS_REG_PRESENT_SPEED      58  /* 2 bytes */
#define FSTS_REG_PRESENT_LOAD       60  /* 2 bytes */
#define FSTS_REG_PRESENT_VOLTAGE    62
#define FSTS_REG_PRESENT_TEMPERATURE 63
#define FSTS_REG_ASYNC_WRITE_FLAG   64
#define FSTS_REG_STATUS             65
#define FSTS_REG_MOVING             66
#define FSTS_REG_PRESENT_CURRENT    69  /* 2 bytes */

/* --------------------------------------------------------------------------
 * Register blocks
 * -------------------------------------------------------------------------- */

/** EEPROM registers 0..36 (address 2 is reserved). */
#define FSTS_EEPROM_START           0
#define FSTS_EEPROM_SIZE            37

/** RAM registers 40..70: torque enable through present current. */
#define FSTS_RAM_START              40
#define FSTS_RAM_SIZE               31

/* --------------------------------------------------------------------------
 * Values
 * -------------------------------------------------------------------------- */

/** Status bits: the servo status register (65) and the reply status byte. */
#define FSTS_STATUS_VOLTAGE         (1u << 0)
#define FSTS_STATUS_SENSOR          (1u << 1)
#define FSTS_STATUS_TEMPERATURE     (1u << 2)
#define FSTS_STATUS_CURRENT         (1u << 3)
#define FSTS_STATUS_ANGLE           (1u << 4)
#define FSTS_STATUS_OVERLOAD        (1u << 5)

/** Sign bits of sign-magnitude registers. */
#define FSTS_POSITION_SIGN_BIT      15
#define FSTS_SPEED_SIGN_BIT         15
#define FSTS_LOAD_SIGN_BIT          10
#define FSTS_CURRENT_SIGN_BIT       15
#define FSTS_OFFSET_SIGN_BIT        11
#define FSTS_PWM_SIGN_BIT           10

#define FSTS_POSITION_STEPS         4096
#define FSTS_MAX_TORQUE_VALUE       1000
#define FSTS_MAX_PWM                1000
#define FSTS_MAX_POSITION_OFFSET    2047

typedef enum {
    FSTS_MODE_POSITION = 0,
    FSTS_MODE_SPEED = 1,
    FSTS_MODE_PWM = 2,
    FSTS_MODE_STEP = 3,
} fsts_mode_t;

/** Baud rate codes for FSTS_REG_BAUD_RATE. */
typedef enum {
    FSTS_BAUD_1M = 0,
    FSTS_BAUD_500K = 1,
    FSTS_BAUD_250K = 2,
    FSTS_BAUD_128K = 3,
    FSTS_BAUD_115200 = 4,
    FSTS_BAUD_76800 = 5,
    FSTS_BAUD_57600 = 6,
    FSTS_BAUD_38400 = 7,
} fsts_baud_t;

#define FSTS_BAUD_CODE_COUNT        8

/** Bit rate of a baud code, or 0 for an invalid code. */
static inline uint32_t fsts_baud_code_to_rate(fsts_baud_t code)
{
    static const uint32_t rates[FSTS_BAUD_CODE_COUNT] = {
        1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400,
    };
    return (unsigned)code < FSTS_BAUD_CODE_COUNT ? rates[code] : 0;
}

/** Baud code of an exact bit rate. Returns false when the rate has no code. */
static inline bool fsts_baud_rate_to_code(uint32_t rate, fsts_baud_t *code)
{
    for (int i = 0; i < FSTS_BAUD_CODE_COUNT; i++) {
        if (fsts_baud_code_to_rate((fsts_baud_t)i) == rate) {
            *code = (fsts_baud_t)i;
            return true;
        }
    }
    return false;
}

/* --------------------------------------------------------------------------
 * Encoding helpers
 * -------------------------------------------------------------------------- */

/** Encode a signed value as sign-magnitude. The magnitude saturates at the sign bit. */
static inline uint16_t fsts_encode_sm(int32_t value, uint8_t sign_bit)
{
    const uint32_t max = (1u << sign_bit) - 1u;
    uint32_t magnitude = value < 0 ? (uint32_t)(-(int64_t)value) : (uint32_t)value;
    if (magnitude > max) {
        magnitude = max;
    }
    return (uint16_t)(magnitude | (value < 0 ? (1u << sign_bit) : 0u));
}

/** Decode a sign-magnitude value. Bits above the sign bit are ignored. */
static inline int32_t fsts_decode_sm(uint16_t raw, uint8_t sign_bit)
{
    const int32_t magnitude = (int32_t)(raw & ((1u << sign_bit) - 1u));
    return (raw & (1u << sign_bit)) ? -magnitude : magnitude;
}

static inline uint16_t fsts_get_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static inline void fsts_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

/** Register value from a block read starting at base_addr; addr is absolute. */
static inline uint8_t fsts_reg_u8(const uint8_t *regs, uint8_t base_addr, uint8_t addr)
{
    return regs[addr - base_addr];
}

static inline uint16_t fsts_reg_u16(const uint8_t *regs, uint8_t base_addr, uint8_t addr)
{
    return fsts_get_u16(&regs[addr - base_addr]);
}

static inline int32_t fsts_reg_sm(const uint8_t *regs, uint8_t base_addr, uint8_t addr,
                                  uint8_t sign_bit)
{
    return fsts_decode_sm(fsts_reg_u16(regs, base_addr, addr), sign_bit);
}

/** True when a block of len bytes read at base_addr contains the size-byte register at addr. */
static inline bool fsts_reg_in_block(uint8_t base_addr, size_t len, uint8_t addr, size_t size)
{
    return addr >= base_addr && (size_t)addr + size <= (size_t)base_addr + len;
}

/*
 * Decoders for registers with a special encoding. regs is a block read at
 * base_addr that contains the register (see fsts_reg_in_block()).
 */

static inline int16_t fsts_reg_goal_position(const uint8_t *regs, uint8_t base_addr)
{
    return (int16_t)fsts_reg_sm(regs, base_addr, FSTS_REG_GOAL_POSITION, FSTS_POSITION_SIGN_BIT);
}

static inline int16_t fsts_reg_goal_speed(const uint8_t *regs, uint8_t base_addr)
{
    return (int16_t)fsts_reg_sm(regs, base_addr, FSTS_REG_GOAL_SPEED, FSTS_SPEED_SIGN_BIT);
}

static inline int16_t fsts_reg_goal_pwm(const uint8_t *regs, uint8_t base_addr)
{
    return (int16_t)fsts_reg_sm(regs, base_addr, FSTS_REG_GOAL_PWM, FSTS_PWM_SIGN_BIT);
}

static inline int16_t fsts_reg_present_position(const uint8_t *regs, uint8_t base_addr)
{
    return (int16_t)fsts_reg_sm(regs, base_addr, FSTS_REG_PRESENT_POSITION, FSTS_POSITION_SIGN_BIT);
}

/** Steps/s, signed. */
static inline int16_t fsts_reg_present_speed(const uint8_t *regs, uint8_t base_addr)
{
    return (int16_t)fsts_reg_sm(regs, base_addr, FSTS_REG_PRESENT_SPEED, FSTS_SPEED_SIGN_BIT);
}

/** 0.1 % of maximum torque, signed. */
static inline int16_t fsts_reg_present_load(const uint8_t *regs, uint8_t base_addr)
{
    return (int16_t)fsts_reg_sm(regs, base_addr, FSTS_REG_PRESENT_LOAD, FSTS_LOAD_SIGN_BIT);
}

/** 6.5 mA units, signed. */
static inline int16_t fsts_reg_present_current(const uint8_t *regs, uint8_t base_addr)
{
    return (int16_t)fsts_reg_sm(regs, base_addr, FSTS_REG_PRESENT_CURRENT, FSTS_CURRENT_SIGN_BIT);
}

/** Position offset -2047..2047. Bit 12 had no effect on tested firmware and is ignored. */
static inline int16_t fsts_reg_position_offset(const uint8_t *regs, uint8_t base_addr)
{
    return (int16_t)fsts_decode_sm(fsts_reg_u16(regs, base_addr, FSTS_REG_POSITION_OFFSET) & 0x0FFF,
                                   FSTS_OFFSET_SIGN_BIT);
}

/* --------------------------------------------------------------------------
 * Unit conversions
 * -------------------------------------------------------------------------- */

static inline float fsts_steps_to_degrees(int32_t steps)
{
    return (float)steps * (360.0f / FSTS_POSITION_STEPS);
}

static inline int32_t fsts_degrees_to_steps(float degrees)
{
    const float steps = degrees * (FSTS_POSITION_STEPS / 360.0f);
    return (int32_t)(steps < 0 ? steps - 0.5f : steps + 0.5f);
}

/** Present voltage register (0.1 V units) to volts. */
static inline float fsts_voltage_to_volts(uint8_t raw)
{
    return (float)raw * 0.1f;
}

/** Present current register (6.5 mA units) to milliamps. */
static inline float fsts_current_to_ma(int32_t raw)
{
    return (float)raw * 6.5f;
}

/** Present load register (0.1 % units) to percent of maximum torque. */
static inline float fsts_load_to_percent(int32_t raw)
{
    return (float)raw * 0.1f;
}

#ifdef __cplusplus
}
#endif
