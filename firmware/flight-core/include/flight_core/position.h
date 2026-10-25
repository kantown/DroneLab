#ifndef FLIGHT_CORE_POSITION_H
#define FLIGHT_CORE_POSITION_H

#include <stdbool.h>

#include "flight_core/contract.h"
#include "flight_core/geo.h"

/* What navigation reads of the position estimate. */
typedef struct {
    /* World NED from home. */
    Vec3 position_m;
    Vec3 velocity_m_s;
    bool has_home;
    GeoReference home;
    /* North and east, and down, each with a fresh enough correction to fly on. */
    bool horizontal_valid;
    bool vertical_valid;
} PositionEstimate;

typedef struct {
    PositionEstimate estimate;
} PositionState;

/* No home and nothing valid. */
void position_reset(PositionState *state);

#endif
