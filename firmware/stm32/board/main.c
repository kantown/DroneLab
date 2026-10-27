#include <string.h>

#include "board.h"
#include "contract_schema.h"
#include "flight_core/contract.h"
#include "flight_core/frame.h"

/* The bench contract's value (docs/milestones/m6.md), until its schema generates it. */
#ifndef LOG_SOURCE_BENCH
#define LOG_SOURCE_BENCH 3u
#endif

#define CONTROL_DT_S 0.002f
#define HEADER_INTERVAL_STEPS (10u * BOARD_LOOP_HZ)
#define BLINK_STEPS (BOARD_LOOP_HZ / 2u)

typedef struct {
    uint32_t core_id;
    uint32_t source_id;
} BoardIds;

/* The ids LOG_START names flight-core by. Volatile, so LOG_START reads them from this object, the one
   the ELF check holds against core_id.txt, rather than from constants folded into the code. */
const volatile BoardIds board_ids = {FLIGHT_CORE_ID, FLIGHT_CORE_SOURCE_ID};

static const uint8_t description[] = {CONTRACT_SCHEMA_BYTES};
#define DESCRIPTION_CHUNKS ((sizeof description + FRAME_SCHEMA_CHUNK_MAX - 1u) / FRAME_SCHEMA_CHUNK_MAX)

typedef struct {
    LogStart start;
    uint32_t sequence;
    /* The header copy's next frame: 0 its LOG_START, then 1 + each description chunk's index; none
       past the last. A copy goes one frame a step, since a whole one CRCs for longer than a step. */
    uint32_t copy_next;
} Stream;

static uint8_t frame[FRAME_PARSER_CAPACITY];
static uint8_t payload[FRAME_MAX_PAYLOAD];
static uint8_t received[256];

static void send(Stream *stream, uint32_t type, const uint8_t *bytes, size_t length) {
    size_t n = frame_encode(frame, sizeof frame, type, stream->sequence, board_time_us(), bytes, length);
    /* A frame dropped for want of room keeps its sequence number, so the host counts it lost. */
    stream->sequence++;
    if (n > 0u) (void)board_uart_send(frame, n);
}

static void send_copy_frame(Stream *stream) {
    if (stream->copy_next == 0u) {
        send(stream, MESSAGE_TYPE_LOG_START, (const uint8_t *)&stream->start, sizeof stream->start);
    } else {
        uint32_t offset = (stream->copy_next - 1u) * FRAME_SCHEMA_CHUNK_MAX;
        uint32_t left = (uint32_t)sizeof description - offset;
        uint32_t length = left < FRAME_SCHEMA_CHUNK_MAX ? left : FRAME_SCHEMA_CHUNK_MAX;
        SchemaChunk chunk = {.offset = offset, .total_length = (uint32_t)sizeof description};
        memcpy(payload, &chunk, sizeof chunk);
        memcpy(payload + sizeof chunk, description + offset, length);
        send(stream, MESSAGE_TYPE_SCHEMA, payload, sizeof chunk + length);
    }
    stream->copy_next++;
}

int main(void) {
    board_servo_pin_low();
    board_clock_init();
    board_gpio_init();
    board_timers_init();
    BoardIdentity identity;
    board_identity_read(&identity);
    board_uart_init();

    Stream stream = {
        .start =
            {
                .format_version = LOG_FORMAT_VERSION,
                .contract_hash = CONTRACT_HASH,
                .core_id = board_ids.core_id,
                .source_id = board_ids.source_id,
                .session_id = identity.session_id,
                .platform = CORE_PLATFORM_STM32,
                .source = LOG_SOURCE_BENCH,
                .control_dt_s = CONTROL_DT_S,
            },
    };

    board_loop_start();
    board_watchdog_start();
    for (uint32_t step = 0;; step++) {
        (void)board_loop_wait();
        /* Nothing from the host is acted on yet. */
        while (board_uart_read(received, sizeof received) > 0u) {
        }
        if (step % HEADER_INTERVAL_STEPS == 0u) stream.copy_next = 0u;
        if (stream.copy_next <= DESCRIPTION_CHUNKS) send_copy_frame(&stream);
        board_led_set((step / BLINK_STEPS) % 2u == 0u);
        board_watchdog_feed();
    }
}
