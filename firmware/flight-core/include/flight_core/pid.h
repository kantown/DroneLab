#ifndef FLIGHT_CORE_PID_H
#define FLIGHT_CORE_PID_H

typedef struct {
    float kp;
    float ki;
    float kd;
    float i_limit;
    float out_limit;
} PidParams;

typedef struct {
    float i_term;
} PidState;

typedef struct {
    float p;
    float i;
    float d;
    float out;
} PidOutput;

void pid_reset(PidState *state);

/* D acts on the measured rate, not on d(error)/dt: no kick on target steps, no differentiating a noisy angle. */
PidOutput pid_update(PidState *state, const PidParams *params, float error, float rate, float dt);

#endif
