#include <math.h>

#include "flight_core/axis_flight.h"

#define PI_F 3.14159265f

static float clamp01(float x) {
    if (!(x > 0.0f)) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}

/* To (-pi, pi], so the loop always takes the short way round. */
static float wrap_pi(float angle) {
    float wrapped = remainderf(angle, 2.0f * PI_F);
    return wrapped > -PI_F ? wrapped : wrapped + 2.0f * PI_F;
}

void axis_flight_reset(AxisFlightState *state) {
    pid_reset(&state->roll);
    estimator_reset(&state->attitude);
}

AxisFlightOutput axis_flight_update(AxisFlightState *state, const AxisFlightParams *params,
                                    const SensorFrame *sensors, const AxisControlTarget *target,
                                    float dt) {
    AxisFlightOutput out = {0};

    EstimatorStatus status = estimator_update(&state->attitude, &params->attitude,
                                              &sensors->gyro_rad_s, &sensors->accel_m_s2, dt,
                                              ESTIMATOR_NO_BIAS_SEED);
    out.attitude = state->attitude.attitude;
    out.gyro_bias_rad_s = state->attitude.gyro_bias_rad_s;

    if (status == ESTIMATOR_REJECTED || !isfinite(target->roll_rad)) {
        out.flags = FLIGHT_FLAG_FAILSAFE;
    }
    /* A core that does not know its attitude never spins the motors, failsafe or not. */
    if (!state->attitude.aligned) {
        out.flags |= FLIGHT_FLAG_UNALIGNED;
        return out;
    }
    if (out.flags != 0) {
        out.motor_left = clamp01(params->base_throttle);
        out.motor_right = out.motor_left;
        return out;
    }

    float error = wrap_pi(target->roll_rad - estimator_roll_rad(&state->attitude.attitude));
    float rate = sensors->gyro_rad_s.x - state->attitude.gyro_bias_rad_s.x;
    out.roll_pid = pid_update(&state->roll, &params->roll, error, rate, dt);

    /* Positive roll is right side down (body FRD), so a positive correction lifts the left side. */
    out.motor_left = clamp01(params->base_throttle + out.roll_pid.out);
    out.motor_right = clamp01(params->base_throttle - out.roll_pid.out);
    return out;
}
