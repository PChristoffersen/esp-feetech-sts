/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include <string.h>

#include "fsts_packet.h"

enum {
    STATE_HEADER1,
    STATE_HEADER2,
    STATE_ID,
    STATE_LENGTH,
    STATE_DATA,
};

/* --------------------------------------------------------------------------
 * Stream decoder
 * -------------------------------------------------------------------------- */

void fsts_decoder_reset(fsts_decoder_t *dec)
{
    dec->state = STATE_HEADER1;
    dec->id = 0;
    dec->length = 0;
    dec->index = 0;
    dec->count_skipped = true;
    dec->skipped = 0;
}

fsts_decode_result_t fsts_decoder_step(fsts_decoder_t *dec, uint8_t byte)
{
    switch (dec->state) {
    case STATE_HEADER1:
        if (byte == 0xFF) {
            dec->state = STATE_HEADER2;
        } else if (dec->count_skipped) {
            dec->skipped++;
        }
        break;
    case STATE_HEADER2:
        if (byte == 0xFF) {
            dec->state = STATE_ID;
        } else {
            if (dec->count_skipped) {
                dec->skipped += 2;
            }
            dec->state = STATE_HEADER1;
        }
        break;
    case STATE_ID:
        // Extra 0xFF bytes before the ID are tolerated as header padding
        if (byte != 0xFF) {
            dec->id = byte;
            dec->state = STATE_LENGTH;
        }
        break;
    case STATE_LENGTH:
        dec->length = byte;
        dec->index = 0;
        if (byte >= 2) {
            dec->state = STATE_DATA;
        } else {
            if (dec->count_skipped) {
                dec->skipped += 4;
            }
            dec->state = STATE_HEADER1;
        }
        break;
    case STATE_DATA:
        dec->data[dec->index++] = byte;
        if (dec->index < dec->length) {
            break;
        }
        dec->state = STATE_HEADER1;
        {
            uint32_t sum = (uint32_t)dec->id + dec->length;
            for (size_t i = 0; i + 1 < dec->length; i++) {
                sum += dec->data[i];
            }
            return (uint8_t)~sum == dec->data[dec->length - 1] ? FSTS_DECODE_PACKET : FSTS_DECODE_BAD_CHECKSUM;
        }
    }
    return FSTS_DECODE_NONE;
}

size_t fsts_decoder_safe_read_len(const fsts_decoder_t *dec)
{
    // Outside DATA the decoder needs at least the bytes up to LEN before a frame can end
    switch (dec->state) {
    case STATE_HEADER1:
        return 4;
    case STATE_HEADER2:
        return 3;
    case STATE_ID:
        return 2;
    case STATE_LENGTH:
        return 1;
    default:
        return (size_t)dec->length - dec->index;
    }
}

static void fill_packet(const fsts_decoder_t *dec, fsts_packet_t *packet)
{
    const size_t param_count = fsts_decoder_frame_param_count(dec);
    packet->id = dec->id;
    packet->code = dec->data[0];
    packet->truncated = param_count > FSTS_PACKET_MAX_PARAMS;
    packet->param_count = (uint8_t)(packet->truncated ? FSTS_PACKET_MAX_PARAMS : param_count);
    memcpy(packet->params, &dec->data[1], packet->param_count);
    packet->checksum = dec->data[dec->length - 1];
}

fsts_decode_result_t fsts_decoder_decode(fsts_decoder_t *dec, uint8_t byte, fsts_packet_t *packet)
{
    const fsts_decode_result_t result = fsts_decoder_step(dec, byte);
    if (result != FSTS_DECODE_NONE) {
        fill_packet(dec, packet);
    }
    return result;
}

/* The current frame's bytes after its header (ID, LEN, data so far). */
static size_t frame_bytes_after_header(const fsts_decoder_t *dec, uint8_t *out)
{
    size_t count = 0;
    if (dec->state == STATE_LENGTH || dec->state == STATE_DATA) {
        out[count++] = dec->id;
    }
    if (dec->state == STATE_DATA) {
        out[count++] = dec->length;
        memcpy(out + count, dec->data, dec->index);
        count += dec->index;
    }
    return count;
}

static void replay(fsts_decoder_t *dec, const uint8_t *bytes, size_t count, bool count_skipped,
                   fsts_decoder_sink_t sink, void *ctx)
{
    const bool count_before = dec->count_skipped;
    dec->count_skipped = count_skipped;
    fsts_packet_t packet;
    for (size_t i = 0; i < count; i++) {
        const fsts_decode_result_t result = fsts_decoder_decode(dec, bytes[i], &packet);
        if (result != FSTS_DECODE_NONE) {
            // Bad frames found while replaying are reported but not replayed again
            sink(ctx, result, &packet);
        }
    }
    dec->count_skipped = count_before;
}

void fsts_decoder_push(fsts_decoder_t *dec, uint8_t byte, fsts_decoder_sink_t sink, void *ctx)
{
    // Captured before decoding moves on: the frame's bytes after its header
    uint8_t frame[2 + 255];
    size_t frame_count = 0;
    if (dec->state == STATE_DATA && dec->index + 1u == dec->length) {
        frame_count = frame_bytes_after_header(dec, frame);
        frame[frame_count++] = byte;
    }
    fsts_packet_t packet;
    const fsts_decode_result_t result = fsts_decoder_decode(dec, byte, &packet);
    if (result == FSTS_DECODE_NONE) {
        return;
    }
    sink(ctx, result, &packet);
    if (result == FSTS_DECODE_BAD_CHECKSUM) {
        // The bad frame was already reported; its bytes are not noise as well
        replay(dec, frame, frame_count, false, sink, ctx);
    }
}

void fsts_decoder_abandon(fsts_decoder_t *dec, fsts_decoder_sink_t sink, void *ctx)
{
    // Each pass drops at least the header, so this ends
    while (dec->state != STATE_HEADER1) {
        uint8_t frame[2 + 255];
        const size_t count = frame_bytes_after_header(dec, frame);
        dec->skipped += dec->state == STATE_HEADER2 ? 1 : 2;
        dec->state = STATE_HEADER1;
        replay(dec, frame, count, true, sink, ctx);
    }
}

bool fsts_decoder_in_frame(const fsts_decoder_t *dec)
{
    return dec->state != STATE_HEADER1;
}

uint32_t fsts_decoder_take_skipped(fsts_decoder_t *dec)
{
    const uint32_t count = dec->skipped;
    dec->skipped = 0;
    return count;
}

/* --------------------------------------------------------------------------
 * Reply matcher
 * -------------------------------------------------------------------------- */

void fsts_reply_matcher_reset(fsts_reply_matcher_t *m)
{
    memset(m, 0, sizeof(*m));
}

void fsts_reply_matcher_on_request(fsts_reply_matcher_t *m, const fsts_packet_t *request, uint32_t time_ms)
{
    m->pending_valid = false;
    if (request->truncated) {
        return;
    }
    m->pending_id_count = 0;
    if (request->code == FSTS_INST_READ || request->code == FSTS_INST_SYNC_READ) {
        if (request->param_count < 2) {
            return;
        }
        m->pending_address = request->params[0];
        m->pending_length = request->params[1];
        if (request->code == FSTS_INST_SYNC_READ) {
            m->pending_id_count = (uint8_t)(request->param_count - 2);
            memcpy(m->pending_ids, &request->params[2], m->pending_id_count);
        }
    } else if (request->code != FSTS_INST_PING) {
        return;
    }
    m->pending_valid = true;
    m->pending_instruction = request->code;
    m->pending_id = request->id;
    m->pending_time_ms = time_ms;
}

static bool matches_pending(const fsts_reply_matcher_t *m, const fsts_packet_t *reply, uint32_t time_ms)
{
    if (!m->pending_valid || time_ms - m->pending_time_ms > FSTS_REPLY_MATCH_TIMEOUT_MS) {
        return false;
    }
    if (m->pending_instruction == FSTS_INST_SYNC_READ) {
        for (size_t i = 0; i < m->pending_id_count; i++) {
            if (m->pending_ids[i] == reply->id) {
                return true;
            }
        }
        return false;
    }
    return m->pending_id == reply->id ||
           (m->pending_instruction == FSTS_INST_PING && m->pending_id == FSTS_BROADCAST_ID);
}

bool fsts_reply_matcher_is_expected_reply(const fsts_reply_matcher_t *m, const fsts_packet_t *packet,
                                          uint32_t time_ms, uint32_t window_ms)
{
    if (packet->truncated || time_ms - m->pending_time_ms > window_ms || !matches_pending(m, packet, time_ms)) {
        return false;
    }
    const uint8_t expected_params = m->pending_instruction == FSTS_INST_PING ? 0 : m->pending_length;
    if (packet->param_count != expected_params) {
        return false;
    }
    // Replies follow within about a millisecond; a later identical packet is a resend
    const bool same_as_request = packet->code == m->pending_instruction &&
        (m->pending_instruction == FSTS_INST_PING ||
         (m->pending_instruction == FSTS_INST_READ && packet->params[0] == m->pending_address &&
          packet->params[1] == m->pending_length));
    return !(same_as_request && time_ms - m->pending_time_ms >= FSTS_RETRY_MIN_GAP_MS);
}

bool fsts_reply_matcher_on_reply(fsts_reply_matcher_t *m, const fsts_packet_t *reply, uint32_t time_ms,
                                 fsts_reply_match_t *match)
{
    if (reply->truncated) {
        return false;
    }
    const bool matched = matches_pending(m, reply, time_ms);
    memset(match, 0, sizeof(*match));
    match->id = reply->id;
    if (matched && m->pending_instruction != FSTS_INST_PING && reply->param_count == m->pending_length) {
        match->has_registers = true;
        match->address = m->pending_address;
        match->length = m->pending_length;
        match->data = reply->params;
    }
    // A sync read is answered by several servos; other requests get one reply
    if (matched && m->pending_instruction != FSTS_INST_SYNC_READ) {
        m->pending_valid = false;
    }
    return true;
}
