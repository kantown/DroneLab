#include <emscripten.h>
#include <stddef.h>
#include <stdint.h>

#include "flight_core/flight.h"

/* One controller per module instance; instantiate the module again for a second one. */
static FlightState state;
static FlightParams params;
static SensorFrame sensors;
static ControlTarget target;
static FlightOutput output;

/* Order must match layoutTable() in packages/flight-wasm/src/contract.ts. */
static const uint32_t layout[] = {
    sizeof(SensorFrame),
    offsetof(SensorFrame, roll_rad),
    offsetof(SensorFrame, roll_rate_rad_s),

    sizeof(ControlTarget),
    offsetof(ControlTarget, roll_rad),

    sizeof(FlightParams),
    offsetof(FlightParams, roll.kp),
    offsetof(FlightParams, roll.ki),
    offsetof(FlightParams, roll.kd),
    offsetof(FlightParams, roll.i_limit),
    offsetof(FlightParams, roll.out_limit),
    offsetof(FlightParams, base_throttle),

    sizeof(FlightOutput),
    offsetof(FlightOutput, motor_left),
    offsetof(FlightOutput, motor_right),
    offsetof(FlightOutput, roll_pid.p),
    offsetof(FlightOutput, roll_pid.i),
    offsetof(FlightOutput, roll_pid.d),
    offsetof(FlightOutput, roll_pid.out),
    offsetof(FlightOutput, flags),
};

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
