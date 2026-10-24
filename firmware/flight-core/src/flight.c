#include <math.h>

#include "flight_core/flight.h"

static float clamp01(float x) {
    if (!(x > 0.0f)) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}

void flight_reset(FlightState *state) {
    pid_reset(&state->roll);
}

FlightOutput flight_update(FlightState *state, const FlightParams *params,
                           const SensorFrame *sensors, const ControlTarget *target,
                           float dt) {
    FlightOutput out = {0};

    if (!isfinite(sensors->roll_rad) || !isfinite(sensors->roll_rate_rad_s) ||
        !isfinite(target->roll_rad)) {
        out.flags = FLIGHT_FLAG_FAILSAFE;
        out.motor_left = clamp01(params->base_throttle);
        out.motor_right = out.motor_left;
        return out;
    }

    out.roll_pid = pid_update(&state->roll, &params->roll, target->roll_rad - sensors->roll_rad,
                              sensors->roll_rate_rad_s, dt);

    /* Positive roll is right side down (body FRD), so a positive correction lifts the left side. */
    out.motor_left = clamp01(params->base_throttle + out.roll_pid.out);
    out.motor_right = clamp01(params->base_throttle - out.roll_pid.out);
    return out;
}
