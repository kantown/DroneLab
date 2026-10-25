#include <emscripten.h>
#include <stdint.h>

#include "contract_layout.h"
#include "flight_core/axis_flight.h"

/* One controller per module instance; instantiate the module again for a second one. */
static AxisFlightState state;
static AxisFlightParams params;
static SensorFrame sensors;
static AxisControlTarget target;
static AxisFlightOutput output;

static const uint32_t layout[] = {CONTRACT_LAYOUT};

EMSCRIPTEN_KEEPALIVE const uint32_t *fc_layout(void) {
    return layout;
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_layout_len(void) {
    return sizeof layout / sizeof layout[0];
}

EMSCRIPTEN_KEEPALIVE AxisFlightParams *fc_axis_params(void) {
    return &params;
}

EMSCRIPTEN_KEEPALIVE SensorFrame *fc_sensors(void) {
    return &sensors;
}

EMSCRIPTEN_KEEPALIVE AxisControlTarget *fc_axis_target(void) {
    return &target;
}

EMSCRIPTEN_KEEPALIVE AxisFlightOutput *fc_axis_output(void) {
    return &output;
}

EMSCRIPTEN_KEEPALIVE void fc_axis_reset(void) {
    axis_flight_reset(&state);
}

EMSCRIPTEN_KEEPALIVE void fc_axis_update(float dt) {
    output = axis_flight_update(&state, &params, &sensors, &target, dt);
}
