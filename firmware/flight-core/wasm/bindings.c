#include <emscripten.h>
#include <stdint.h>

#include "contract_layout.h"
#include "flight_core/axis_flight.h"
#include "flight_core/flight.h"

/* One quad and one axis controller per module instance, sharing the sensor frame; instantiate the
   module again for a second of either. */
static FlightState state;
static FlightParams params;
static ControlTarget target;
static FlightOutput output;
static AxisFlightState axis_state;
static AxisFlightParams axis_params;
static AxisControlTarget axis_target;
static AxisFlightOutput axis_output;
static SensorFrame sensors;

static const uint32_t layout[] = {CONTRACT_LAYOUT};

EMSCRIPTEN_KEEPALIVE const uint32_t *fc_layout(void) {
    return layout;
}

EMSCRIPTEN_KEEPALIVE uint32_t fc_layout_len(void) {
    return sizeof layout / sizeof layout[0];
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

EMSCRIPTEN_KEEPALIVE void fc_reset(void) {
    flight_reset(&state);
}

EMSCRIPTEN_KEEPALIVE void fc_update(float dt) {
    output = flight_update(&state, &params, &sensors, &target, dt);
}

EMSCRIPTEN_KEEPALIVE AxisFlightParams *fc_axis_params(void) {
    return &axis_params;
}

EMSCRIPTEN_KEEPALIVE AxisControlTarget *fc_axis_target(void) {
    return &axis_target;
}

EMSCRIPTEN_KEEPALIVE AxisFlightOutput *fc_axis_output(void) {
    return &axis_output;
}

EMSCRIPTEN_KEEPALIVE void fc_axis_reset(void) {
    axis_flight_reset(&axis_state);
}

EMSCRIPTEN_KEEPALIVE void fc_axis_update(float dt) {
    axis_output = axis_flight_update(&axis_state, &axis_params, &sensors, &axis_target, dt);
}
