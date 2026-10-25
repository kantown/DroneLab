#ifndef FLIGHT_CORE_FLIGHT_H
#define FLIGHT_CORE_FLIGHT_H

#include "flight_core/contract.h"
#include "flight_core/estimator.h"
#include "flight_core/pid.h"

typedef struct {
    PidState roll;
    EstimatorState attitude;
} FlightState;

void flight_reset(FlightState *state);

/* Motor outputs are always finite and within [0, 1]. */
FlightOutput flight_update(FlightState *state, const FlightParams *params,
                           const SensorFrame *sensors, const ControlTarget *target,
                           float dt);

#endif
