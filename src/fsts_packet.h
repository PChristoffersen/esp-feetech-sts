/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

/* Private frame encoding and raw decoder access shared by the bus layer. */

#include <stddef.h>
#include <stdint.h>

#include "feetech_sts_decoder.h"
#include "feetech_sts_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Offset of the first parameter byte in a request frame. */
#define FSTS_FRAME_PARAMS_OFFSET 5

uint8_t fsts_checksum(const uint8_t *bytes, size_t count);

/**
 * Complete a request frame in buf whose parameters were already written at
 * buf + FSTS_FRAME_PARAMS_OFFSET. Returns the total frame size.
 */
size_t fsts_frame_finish(uint8_t *buf, uint8_t id, uint8_t instruction, size_t param_count);

/**
 * Feed one byte without copying the frame out. When a frame completes the
 * raw frame stays readable through the accessors below until the next byte.
 */
fsts_decode_result_t fsts_decoder_step(fsts_decoder_t *dec, uint8_t byte);

/** Bytes that can be read without passing the end of the next complete frame. */
size_t fsts_decoder_safe_read_len(const fsts_decoder_t *dec);

static inline uint8_t fsts_decoder_frame_id(const fsts_decoder_t *dec)
{
    return dec->id;
}

static inline uint8_t fsts_decoder_frame_code(const fsts_decoder_t *dec)
{
    return dec->data[0];
}

static inline size_t fsts_decoder_frame_param_count(const fsts_decoder_t *dec)
{
    return (size_t)dec->length - 2u;
}

static inline const uint8_t *fsts_decoder_frame_params(const fsts_decoder_t *dec)
{
    return &dec->data[1];
}

#ifdef __cplusplus
}
#endif
