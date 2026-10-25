#ifndef FLIGHT_CORE_AXIS_FLIGHT_H
#define FLIGHT_CORE_AXIS_FLIGHT_H

#include "flight_core/contract.h"
#include "flight_core/estimator.h"
#include "flight_core/pid.h"

typedef struct {
    PidState roll;
    EstimatorState attitude;
} AxisFlightState;

void axis_flight_reset(AxisFlightState *state);

/* Motor outputs are always finite and within [0, 1]. */
AxisFlightOutput axis_flight_update(AxisFlightState *state, const AxisFlightParams *params,
                                    const SensorFrame *sensors, const AxisControlTarget *target,
                                    float dt);

#endif
