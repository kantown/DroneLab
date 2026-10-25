#include "flight_core/position.h"

void position_reset(PositionState *state) {
    state->estimate = (PositionEstimate){0};
}
