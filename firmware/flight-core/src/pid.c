#include "flight_core/pid.h"

static float clampf(float x, float limit) {
    if (x > limit) return limit;
    if (x < -limit) return -limit;
    return x;
}

void pid_reset(PidState *state) {
    state->i_term = 0.0f;
}

PidOutput pid_update(PidState *state, const PidParams *params, float error, float rate, float dt) {
    /* false for NaN too. ki is applied per step, so changing ki live does not step the output. */
    if (dt > 0.0f) {
        state->i_term = clampf(state->i_term + params->ki * error * dt, params->i_limit);
    }

    PidOutput out;
    out.p = params->kp * error;
    out.i = state->i_term;
    out.d = -params->kd * rate;
    out.out = clampf(out.p + out.i + out.d, params->out_limit);
    return out;
}
