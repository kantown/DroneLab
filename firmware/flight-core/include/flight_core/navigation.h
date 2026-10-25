#ifndef FLIGHT_CORE_NAVIGATION_H
#define FLIGHT_CORE_NAVIGATION_H

#include "flight_core/contract.h"
#include "flight_core/pid.h"

/* The cascade above the angle loop: position to velocity to acceleration, per NED axis. */
typedef struct {
    PidState velocity_north;
    PidState velocity_east;
    PidState climb;
} NavigationState;

void navigation_reset(NavigationState *state);

#endif
