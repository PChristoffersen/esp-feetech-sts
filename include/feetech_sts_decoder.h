/*
 * SPDX-FileCopyrightText: 2026 Peter Christoffersen
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

/**
 * @file feetech_sts_decoder.h
 * @brief Passive decoding of Feetech STS bus traffic.
 *
 * These helpers never touch a bus. They interpret bytes observed elsewhere, for
 * example while forwarding traffic between a PC and the servos or while
 * listening to a bus driven by another controller. All state lives in
 * caller-allocated structs; nothing is allocated and no clock is read.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

#ifdef CONFIG_FSTS_PACKET_MAX_PARAMS
#define FSTS_PACKET_MAX_PARAMS CONFIG_FSTS_PACKET_MAX_PARAMS
#else
#define FSTS_PACKET_MAX_PARAMS 48
#endif

/** A decoded frame: FF FF ID LEN CODE PARAMS... CHECKSUM */
typedef struct {
    uint8_t id;
    uint8_t code;          /**< Instruction for requests, status byte for replies */
    uint8_t param_count;   /**< Number of bytes stored in params */
    bool truncated;        /**< More than FSTS_PACKET_MAX_PARAMS parameters; params holds the first ones */
    uint8_t checksum;      /**< As received; wrong when reported as FSTS_DECODE_BAD_CHECKSUM */
    uint8_t params[FSTS_PACKET_MAX_PARAMS];
} fsts_packet_t;

typedef enum {
    FSTS_DECODE_NONE,          /**< Byte consumed, no frame completed */
    FSTS_DECODE_PACKET,        /**< Valid frame */
    FSTS_DECODE_BAD_CHECKSUM,  /**< Complete frame whose checksum did not match */
} fsts_decode_result_t;

/** Stream decoder state. Treat the fields as private. */
typedef struct {
    uint8_t state;
    uint8_t id;
    uint8_t length;
    uint8_t index;
    bool count_skipped;
    uint32_t skipped;
    uint8_t data[255];
} fsts_decoder_t;

/** Called for every completed frame (valid or bad checksum). */
typedef void (*fsts_decoder_sink_t)(void *ctx, fsts_decode_result_t result, const fsts_packet_t *packet);

/** Initialise or reset a decoder; also clears the skipped-byte count. */
void fsts_decoder_reset(fsts_decoder_t *dec);

/**
 * Feed one byte. Returns the result and fills packet when a frame completes.
 * Bad frames are dropped and the decoder resynchronises on the next header.
 */
fsts_decode_result_t fsts_decoder_decode(fsts_decoder_t *dec, uint8_t byte, fsts_packet_t *packet);

/**
 * Stream decoding with resynchronisation. Like fsts_decoder_decode(), but after
 * a bad checksum the bytes following that frame's header are scanned again, so
 * frames swallowed by a corrupted length byte are still reported.
 */
void fsts_decoder_push(fsts_decoder_t *dec, uint8_t byte, fsts_decoder_sink_t sink, void *ctx);

/**
 * The line went idle. A frame cannot continue across a gap, so an unfinished
 * frame is dropped and its bytes after the header are scanned again.
 */
void fsts_decoder_abandon(fsts_decoder_t *dec, fsts_decoder_sink_t sink, void *ctx);

/** True while the decoder is inside a frame. */
bool fsts_decoder_in_frame(const fsts_decoder_t *dec);

/** Bytes discarded outside frames since the last call. */
uint32_t fsts_decoder_take_skipped(fsts_decoder_t *dec);

/* --------------------------------------------------------------------------
 * Reply matching
 * -------------------------------------------------------------------------- */

/** Replies older than this (relative to their request) are not matched. */
#define FSTS_REPLY_MATCH_TIMEOUT_MS 100
/** A copy of the pending request arriving at least this late is a retry, not a reply. */
#define FSTS_RETRY_MIN_GAP_MS       2

/** A reply matched against the request it answers. */
typedef struct {
    uint8_t id;
    bool has_registers;    /**< data holds length register values starting at address */
    uint8_t address;
    uint8_t length;
    const uint8_t *data;   /**< Points into the reply packet passed to on_reply */
} fsts_reply_match_t;

/** Reply matcher state. Treat the fields as private. */
typedef struct {
    bool pending_valid;
    uint8_t pending_instruction;
    uint8_t pending_id;
    uint8_t pending_address;
    uint8_t pending_length;
    uint8_t pending_id_count;
    uint32_t pending_time_ms;
    uint8_t pending_ids[FSTS_PACKET_MAX_PARAMS];
} fsts_reply_matcher_t;

/**
 * Pairs requests with the replies that follow them on the half-duplex bus.
 * Feed both directions in arrival order. PING, READ and SYNC READ requests are
 * tracked; any other request clears the pending one.
 */
void fsts_reply_matcher_reset(fsts_reply_matcher_t *m);
void fsts_reply_matcher_on_request(fsts_reply_matcher_t *m, const fsts_packet_t *request, uint32_t time_ms);

/**
 * Returns false when the reply cannot be used (truncated). Otherwise fills
 * match; has_registers is set only when the reply answers a pending READ or
 * SYNC READ with the requested length.
 */
bool fsts_reply_matcher_on_reply(fsts_reply_matcher_t *m, const fsts_packet_t *reply, uint32_t time_ms,
                                 fsts_reply_match_t *match);

/**
 * For a stream where requests and replies share one line (listening on the
 * bus): true when packet looks like the reply to the pending request, i.e. it
 * arrives within window_ms, comes from an addressed servo and has the expected
 * parameter count. Anything else should be treated as a request.
 */
bool fsts_reply_matcher_is_expected_reply(const fsts_reply_matcher_t *m, const fsts_packet_t *packet,
                                          uint32_t time_ms, uint32_t window_ms);

#ifdef __cplusplus
}
#endif
