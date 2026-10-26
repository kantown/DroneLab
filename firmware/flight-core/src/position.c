#include "flight_core/position.h"

void position_reset(PositionState *state) {
    *state = (PositionState){0};
}
