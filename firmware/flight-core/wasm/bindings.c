#include <emscripten.h>
#include <stddef.h>
#include <stdint.h>

#include "contract_layout.h"
#include "contract_schema.h"
#include "flight_core/flight.h"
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
