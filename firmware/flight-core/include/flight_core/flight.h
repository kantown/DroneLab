#ifndef FLIGHT_CORE_FLIGHT_H
#define FLIGHT_CORE_FLIGHT_H

#include <stdint.h>

#include "flight_core/pid.h"

/* M0 contract, single roll axis. Mirrored by hand in packages/flight-wasm/src/contract.ts:
   change both in the same commit. */

typedef struct {
    float roll_rad;
    float roll_rate_rad_s;
} SensorFrame;

typedef struct {
    float roll_rad;
} ControlTarget;

typedef struct {
    PidParams roll;
    float base_throttle;
} FlightParams;

typedef struct {
    PidState roll;
} FlightState;

/* Non-finite sensors or target: no correction (both motors at base throttle), PID state untouched. */
#define FLIGHT_FLAG_FAILSAFE (1u << 0)

typedef struct {
    float motor_left;
    float motor_right;
    PidOutput roll_pid;
    uint32_t flags;
} FlightOutput;

void flight_reset(FlightState *state);

/* Motor outputs are always finite and within [0, 1]. */
FlightOutput flight_update(FlightState *state, const FlightParams *params,
                           const SensorFrame *sensors, const ControlTarget *target,
                           float dt);

#endif
