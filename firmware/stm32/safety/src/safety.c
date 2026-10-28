#include "safety/safety.h"

static bool within_timeout(bool seen, uint32_t at_us, uint32_t now_us) {
    return seen && now_us - at_us <= SAFETY_HEARTBEAT_TIMEOUT_US;
}

void safety_init(SafetyGate *gate, uint32_t modes, bool after_watchdog_reset) {
    *gate = (SafetyGate){
        .modes = modes,
        .disarm_reason = after_watchdog_reset ? DISARM_REASON_WATCHDOG_RESET : DISARM_REASON_BOOT,
    };
}

void safety_heartbeat(SafetyGate *gate, uint32_t contract_hash, uint32_t now_us) {
    gate->heartbeat_seen = true;
    gate->heartbeat_us = now_us;
    gate->contract_match = contract_hash == CONTRACT_HASH;
    if (gate->contract_match) {
        gate->matched_seen = true;
        gate->matched_us = now_us;
    }
}

void safety_step(SafetyGate *gate, uint32_t now_us) {
    if (!within_timeout(gate->heartbeat_seen, gate->heartbeat_us, now_us)) gate->heartbeat_seen = false;
    if (within_timeout(gate->matched_seen, gate->matched_us, now_us)) return;
    gate->matched_seen = false;
    safety_disarm(gate, DISARM_REASON_HEARTBEAT_LOST);
}

bool safety_heartbeat_fresh(const SafetyGate *gate, uint32_t now_us) {
    return within_timeout(gate->heartbeat_seen, gate->heartbeat_us, now_us);
}

SafetyRefusal safety_arm(SafetyGate *gate, ArmMode mode, uint32_t now_us) {
    bool taken = mode < 32u && ((gate->modes >> mode) & 1u) != 0u;
    if (!taken || (gate->mode != 0u && gate->mode != mode)) return (SafetyRefusal){ERROR_OUT_OF_RANGE, mode};
    if (!gate->contract_match || !within_timeout(gate->matched_seen, gate->matched_us, now_us)) {
        return (SafetyRefusal){ERROR_NO_HEARTBEAT, 0u};
    }
    gate->mode = mode;
    return (SafetyRefusal){0u, 0u};
}

void safety_disarm(SafetyGate *gate, DisarmReason reason) {
    if (gate->mode == 0u) return;
    gate->mode = 0u;
    gate->disarm_reason = reason;
}
