#include <emscripten.h>
#include <stdint.h>

#include "contract_layout.h"
#include "flight_core/flight.h"

/* One controller per module instance; instantiate the module again for a second one. */
static FlightState state;
static FlightParams params;
static SensorFrame sensors;
static ControlTarget target;
static FlightOutput output;

static const uint32_t layout[] = {CONTRACT_LAYOUT};

EMSCRIPTEN_KEEPALIVE const uint32_t *fc_layout(void) {
    return layout;
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_layout_len(void) {
    return sizeof layout / sizeof layout[0];
}

EMSCRIPTEN_KEEPALIVE FlightParams *fc_params(void) {
    return &params;
}

EMSCRIPTEN_KEEPALIVE SensorFrame *fc_sensors(void) {
    return &sensors;
}

EMSCRIPTEN_KEEPALIVE ControlTarget *fc_target(void) {
    return &target;
}

EMSCRIPTEN_KEEPALIVE FlightOutput *fc_output(void) {
    return &output;
}

EMSCRIPTEN_KEEPALIVE void fc_reset(void) {
    flight_reset(&state);
}

EMSCRIPTEN_KEEPALIVE void fc_update(float dt) {
    output = flight_update(&state, &params, &sensors, &target, dt);
}
