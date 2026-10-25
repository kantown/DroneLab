#include "flight_core/navigation.h"

void navigation_reset(NavigationState *state) {
    pid_reset(&state->velocity_north);
    pid_reset(&state->velocity_east);
    pid_reset(&state->climb);
}
