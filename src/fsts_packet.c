/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "fsts_packet.h"

uint8_t fsts_checksum(const uint8_t *bytes, size_t count)
{
    uint32_t sum = 0;
    for (size_t i = 0; i < count; i++) {
        sum += bytes[i];
    }
    return (uint8_t)~sum;
}

size_t fsts_frame_finish(uint8_t *buf, uint8_t id, uint8_t instruction, size_t param_count)
{
    buf[0] = 0xFF;
    buf[1] = 0xFF;
    buf[2] = id;
    buf[3] = (uint8_t)(param_count + 2u);
    buf[4] = instruction;
    // Checksum covers ID, LEN, instruction and parameters
    buf[FSTS_FRAME_PARAMS_OFFSET + param_count] = fsts_checksum(&buf[2], param_count + 3u);
    return param_count + FSTS_FRAME_OVERHEAD;
}
