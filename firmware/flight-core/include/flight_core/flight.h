#ifndef FLIGHT_CORE_FLIGHT_H
#define FLIGHT_CORE_FLIGHT_H

#include <stdbool.h>

#include "flight_core/contract.h"
#include "flight_core/estimator.h"
#include "flight_core/pid.h"

typedef struct {
    PidState roll_rate;
    PidState pitch_rate;
    PidState yaw_rate;
    /* What D needs: the rate at the last rate-loop tick and its low-passed derivative, both
       meaningful only once primed. */
    bool rate_primed;
    Vec3 last_rate_rad_s;
    Vec3 rate_derivative_rad_s2;
    EstimatorState attitude;
} FlightState;

void flight_reset(FlightState *state);

/* Motor outputs are always finite and within [0, 1]. */
FlightOutput flight_update(FlightState *state, const FlightParams *params, const SensorFrame *sensors,
                           const ControlTarget *target, float dt);

/* The angle loop alone: the body rate setpoint that turns this attitude towards the target. */
Vec3 flight_rate_setpoint(const Quat *attitude, const ControlTarget *target, const FlightParams *params);

/* The mixer alone: sets the four motors of `out` from a throttle and a roll, pitch and yaw command. */
void flight_mix(float throttle, const Vec3 *command, FlightOutput *out);

#endif
