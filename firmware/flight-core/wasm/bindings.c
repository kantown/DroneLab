#include <emscripten.h>
#include <stddef.h>
#include <stdint.h>

#include "contract_layout.h"
#include "flight_core/contract_schema.h"
#include "flight_core/flight.h"
#include "flight_core/frame.h"
#include "flight_core/geo.h"

/* One controller per module instance; instantiate the module again for a second. */
static FlightState state;
static FlightParams params;
static ControlTarget target;
static FlightOutput output;
static SensorFrame sensors;
static Waypoint mission[FLIGHT_MISSION_CAPACITY];
static Vec3 ned;

static const uint32_t layout[] = {CONTRACT_LAYOUT};
static const uint32_t values[] = {CONTRACT_VALUES};
#define MESSAGE_ROW(type, size, item_size, max_items, reserved) type, size, item_size, max_items, reserved,
static const uint32_t messages[] = {CONTRACT_MESSAGES(MESSAGE_ROW)};
static const uint8_t schema[] = {CONTRACT_SCHEMA_BYTES};

/* The C codec, for testing against the TS one: one parser, a payload in and a frame out. */
static FrameParser parser;
static uint8_t frame_payload[FRAME_MAX_PAYLOAD];
static uint8_t frame_out[FRAME_PARSER_CAPACITY];
/* kind, fault, bytes, type, sequence, timestamp in us, payload address, length. */
static uint32_t frame_result[8];

EMSCRIPTEN_KEEPALIVE const uint32_t *fc_layout(void) {
    return layout;
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_layout_len(void) {
    return sizeof layout / sizeof layout[0];
}

EMSCRIPTEN_KEEPALIVE const uint32_t *fc_values(void) {
    return values;
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_values_len(void) {
    return sizeof values / sizeof values[0];
}

/* Five numbers a message, in the order of CONTRACT_MESSAGES. */
EMSCRIPTEN_KEEPALIVE const uint32_t *fc_messages(void) {
    return messages;
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_messages_len(void) {
    return sizeof messages / sizeof messages[0];
}

EMSCRIPTEN_KEEPALIVE const uint8_t *fc_schema(void) {
    return schema;
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_schema_len(void) {
    return sizeof schema;
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_contract_hash(void) {
    return CONTRACT_HASH;
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_core_id(void) {
    return FLIGHT_CORE_ID;
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_source_id(void) {
    return FLIGHT_CORE_SOURCE_ID;
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_core_platform(void) {
    return CORE_PLATFORM_WASM;
}

EMSCRIPTEN_KEEPALIVE uint8_t *fc_frame_payload(void) {
    return frame_payload;
}

EMSCRIPTEN_KEEPALIVE const uint8_t *fc_frame_out(void) {
    return frame_out;
}

/* The first `length` bytes of fc_frame_payload() framed into fc_frame_out(): the bytes written, or 0.
   A length over the payload buffer is refused before it is read. */
EMSCRIPTEN_KEEPALIVE uint32_t fc_frame_encode(uint32_t type, uint32_t sequence, uint32_t timestamp_us, uint32_t length) {
    return (uint32_t)frame_encode(frame_out, sizeof frame_out, type, sequence, timestamp_us, frame_payload, length);
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_frame_check_message(uint32_t type, uint32_t length) {
    return (uint32_t)frame_check_message(type, length);
}

EMSCRIPTEN_KEEPALIVE void fc_frame_parser_init(void) {
    frame_parser_init(&parser);
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_frame_parser_push(uint32_t byte) {
    return frame_parser_push(&parser, (uint8_t)byte);
}

EMSCRIPTEN_KEEPALIVE void fc_frame_parser_finish(void) {
    frame_parser_finish(&parser);
}

/* 0 for nothing until more bytes come, otherwise 1 with the result in fc_frame_result(). */
EMSCRIPTEN_KEEPALIVE uint32_t fc_frame_parser_next(void) {
    FrameResult result = {0};
    if (!frame_parser_next(&parser, &result)) return 0;
    frame_result[0] = (uint32_t)result.kind;
    frame_result[1] = (uint32_t)result.fault;
    frame_result[2] = result.bytes;
    frame_result[3] = result.frame.type;
    frame_result[4] = result.frame.sequence;
    frame_result[5] = result.frame.timestamp_us;
    frame_result[6] = (uint32_t)(uintptr_t)result.frame.payload;
    frame_result[7] = result.frame.length;
    return 1;
}

EMSCRIPTEN_KEEPALIVE const uint32_t *fc_frame_result(void) {
    return frame_result;
}

/* The six counters, in the order of FrameCounters. */
EMSCRIPTEN_KEEPALIVE const FrameCounters *fc_frame_counters(void) {
    return &parser.counters;
}

EMSCRIPTEN_KEEPALIVE SensorFrame *fc_sensors(void) {
    return &sensors;
}

EMSCRIPTEN_KEEPALIVE FlightParams *fc_params(void) {
    return &params;
}

EMSCRIPTEN_KEEPALIVE ControlTarget *fc_target(void) {
    return &target;
}

EMSCRIPTEN_KEEPALIVE FlightOutput *fc_output(void) {
    return &output;
}

EMSCRIPTEN_KEEPALIVE Waypoint *fc_mission(void) {
    return mission;
}

/* The first `count` waypoints of fc_mission(); a count over its capacity is refused unread. */
EMSCRIPTEN_KEEPALIVE uint32_t fc_load_mission(uint32_t count, uint32_t current) {
    return flight_load_mission(&state, mission, count, current);
}

/* The mission as the core holds it, so a test can see what a load stored. */
EMSCRIPTEN_KEEPALIVE const Waypoint *fc_mission_items(void) {
    return state.mission.items;
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_mission_count(void) {
    return state.mission.count;
}

/* The core's conversion alone, so a test can hold it against the TS geodesy; NULL for a home whose
   latitude is out of range. */
EMSCRIPTEN_KEEPALIVE const Vec3 *fc_geo_ned(int32_t home_latitude_bam, int32_t home_longitude_bam, int32_t latitude_bam,
                                            int32_t longitude_bam, float altitude_m) {
    GeoReference home;
    if (!geo_reference(&home, home_latitude_bam, home_longitude_bam)) return NULL;
    ned = geo_ned(&home, latitude_bam, longitude_bam, altitude_m);
    return &ned;
}

EMSCRIPTEN_KEEPALIVE void fc_reset(void) {
    flight_reset(&state);
}

EMSCRIPTEN_KEEPALIVE void fc_update(float dt) {
    output = flight_update(&state, &params, &sensors, &target, dt);
}
