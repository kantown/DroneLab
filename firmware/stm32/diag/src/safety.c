#include "diag/safety.h"

static bool within_timeout(bool seen, uint32_t at_us, uint32_t now_us) {
    return seen && now_us - at_us <= DIAG_HEARTBEAT_TIMEOUT_US;
}

void diag_safety_init(DiagSafety *safety, bool after_watchdog_reset) {
    *safety = (DiagSafety){
        .state = BENCH_STATE_DISARMED,
        .disarm_reason = after_watchdog_reset ? DISARM_REASON_WATCHDOG_RESET : DISARM_REASON_BOOT,
    };
}

void diag_safety_heartbeat(DiagSafety *safety, uint32_t contract_hash, uint32_t now_us) {
    safety->heartbeat_seen = true;
    safety->heartbeat_us = now_us;
    safety->contract_match = contract_hash == CONTRACT_HASH;
    if (safety->contract_match) {
        safety->matched_seen = true;
        safety->matched_us = now_us;
    }
}

void diag_safety_step(DiagSafety *safety, uint32_t now_us) {
    if (!within_timeout(safety->heartbeat_seen, safety->heartbeat_us, now_us)) safety->heartbeat_seen = false;
    if (within_timeout(safety->matched_seen, safety->matched_us, now_us)) return;
    safety->matched_seen = false;
    diag_safety_disarm(safety, DISARM_REASON_HEARTBEAT_LOST);
}

bool diag_safety_heartbeat_fresh(const DiagSafety *safety, uint32_t now_us) {
    return within_timeout(safety->heartbeat_seen, safety->heartbeat_us, now_us);
}

DiagRefusal diag_safety_arm(DiagSafety *safety, ArmMode mode, uint32_t now_us) {
    if (mode != ARM_MODE_BENCH) return (DiagRefusal){ERROR_OUT_OF_RANGE, mode};
    if (!safety->contract_match || !within_timeout(safety->matched_seen, safety->matched_us, now_us)) {
        return (DiagRefusal){ERROR_NO_HEARTBEAT, 0u};
    }
    safety->state = BENCH_STATE_BENCH;
    return (DiagRefusal){0u, 0u};
}

void diag_safety_disarm(DiagSafety *safety, DisarmReason reason) {
    if (safety->state != BENCH_STATE_DISARMED) {
        safety->state = BENCH_STATE_DISARMED;
        safety->disarm_reason = reason;
    }
    safety->pulse_us = 0u;
}

DiagRefusal diag_safety_servo(DiagSafety *safety, uint32_t channel, uint32_t pulse_us) {
    if (safety->state != BENCH_STATE_BENCH) return (DiagRefusal){ERROR_NOT_ARMED, 0u};
    if (channel != 0u) return (DiagRefusal){ERROR_OUT_OF_RANGE, channel};
    if (pulse_us < DIAG_SERVO_MIN_US || pulse_us > DIAG_SERVO_MAX_US) {
        return (DiagRefusal){ERROR_OUT_OF_RANGE, pulse_us};
    }
    safety->pulse_us = pulse_us;
    return (DiagRefusal){0u, 0u};
}
