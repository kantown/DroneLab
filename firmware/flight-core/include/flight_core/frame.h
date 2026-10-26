#ifndef FLIGHT_CORE_FRAME_H
#define FLIGHT_CORE_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "flight_core/contract.h"

/* The largest frame, which a parser must hold whole. */
#define FRAME_PARSER_CAPACITY (FRAME_HEADER_SIZE + FRAME_MAX_PAYLOAD + FRAME_CRC_SIZE)

typedef enum {
    FRAME_RESULT_FRAME,
    FRAME_RESULT_FAULT,
    /* The bytes left at the end of a stream from where a frame could start, which hold no complete
       frame. */
    FRAME_RESULT_TRUNCATED,
} FrameResultKind;

typedef enum {
    /* Bytes with no sync pair. */
    FRAME_FAULT_NO_SYNC,
    /* A candidate that lost its first sync byte. */
    FRAME_FAULT_BAD_VERSION,
    /* A length over FRAME_MAX_PAYLOAD. */
    FRAME_FAULT_BAD_LENGTH,
    FRAME_FAULT_BAD_CRC,
    /* A candidate that can no longer complete at the end of the stream, while a frame still follows
       it. */
    FRAME_FAULT_INCOMPLETE,
} FrameFault;

typedef struct {
    uint8_t type;
    uint32_t sequence;
    uint32_t timestamp_us;
    /* Into the parser's buffer, valid until its next call. */
    const uint8_t *payload;
    uint16_t length;
} Frame;

typedef struct {
    FrameResultKind kind;
    Frame frame;
    FrameFault fault;
    /* A fault's skipped bytes, or the truncated tail. */
    uint32_t bytes;
} FrameResult;

typedef struct {
    uint32_t frames;
    uint32_t skipped_bytes;
    uint32_t bad_version;
    uint32_t bad_length;
    uint32_t bad_crc;
    uint32_t truncated_bytes;
} FrameCounters;

/* Frame layer only: sync, version, a length within the maximum and the CRC, whatever the type. A bad
   candidate loses only its first sync byte and the bytes after it are scanned again, so a corrupt
   frame never hides a real one inside or after it. Every byte pushed is reported once: in a frame, a
   fault's skipped bytes or the truncated tail. The same algorithm as FrameParser in
   packages/protocol/src/frame.ts, result for result. */
typedef struct {
    uint8_t buffer[FRAME_PARSER_CAPACITY];
    uint32_t start;
    uint32_t end;
    /* Bytes dropped for want of a sync pair, reported once one comes or the stream ends. */
    uint32_t garbage;
    /* The frame last returned, which stays in the buffer until the next call. */
    uint32_t returned;
    bool finished;
    FrameCounters counters;
} FrameParser;

typedef enum {
    FRAME_MESSAGE_OK,
    FRAME_MESSAGE_WRONG_LENGTH,
    FRAME_MESSAGE_UNKNOWN,
    /* Known, and passed up undecoded: no codec in this contract. */
    FRAME_MESSAGE_RESERVED,
} FrameMessageVerdict;

/* The zlib CRC-32, bitwise. Incremental: frame_crc32(frame_crc32(0, a), b) is the CRC of a then b. */
uint32_t frame_crc32(uint32_t crc, const uint8_t *bytes, size_t length);

/* The message layer's check of a frame against this contract's message table, for the firmware's own
   stream. */
FrameMessageVerdict frame_check_message(uint32_t type, size_t length);

/* The bytes written, or 0, writing nothing, for a type that is reserved or unknown, a length wrong for
   it or over FRAME_MAX_PAYLOAD, or a frame that does not fit `capacity`. */
size_t frame_encode(uint8_t *out, size_t capacity, uint32_t type, uint32_t sequence, uint32_t timestamp_us,
                    const uint8_t *payload, size_t length);

void frame_parser_init(FrameParser *parser);

/* False, dropping the byte, after frame_parser_finish until the parser is drained, or while it is
   full: drain it with frame_parser_next after each byte and it never is. */
bool frame_parser_push(FrameParser *parser, uint8_t byte);

/* The end of the stream: frame_parser_next then drains what is left, and once it returns false the
   parser is empty and takes another stream. */
void frame_parser_finish(FrameParser *parser);

/* False when there is nothing until more bytes come. One byte can complete several results, so call
   it until it returns false. */
bool frame_parser_next(FrameParser *parser, FrameResult *result);

#endif
