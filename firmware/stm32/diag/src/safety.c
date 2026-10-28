#include "diag/safety.h"

void diag_safety_init(DiagSafety *safety, bool after_watchdog_reset) {
    *safety = (DiagSafety){0};
    safety_init(&safety->gate, 1u << ARM_MODE_BENCH, after_watchdog_reset);
}

void diag_safety_heartbeat(DiagSafety *safety, uint32_t contract_hash, uint32_t now_us) {
    safety_heartbeat(&safety->gate, contract_hash, now_us);
}

void diag_safety_step(DiagSafety *safety, uint32_t now_us) {
    safety_step(&safety->gate, now_us);
    if (safety->gate.mode == 0u) safety->pulse_us = 0u;
}

bool diag_safety_heartbeat_fresh(const DiagSafety *safety, uint32_t now_us) {
    return safety_heartbeat_fresh(&safety->gate, now_us);
}

BenchState diag_safety_state(const DiagSafety *safety) {
    return safety->gate.mode == ARM_MODE_BENCH ? BENCH_STATE_BENCH : BENCH_STATE_DISARMED;
}

DiagRefusal diag_safety_arm(DiagSafety *safety, ArmMode mode, uint32_t now_us) {
    return safety_arm(&safety->gate, mode, now_us);
}

void diag_safety_disarm(DiagSafety *safety, DisarmReason reason) {
    safety_disarm(&safety->gate, reason);
    safety->pulse_us = 0u;
}

DiagRefusal diag_safety_servo(DiagSafety *safety, uint32_t channel, uint32_t pulse_us) {
    if (diag_safety_state(safety) != BENCH_STATE_BENCH) return (DiagRefusal){ERROR_NOT_ARMED, 0u};
    if (channel != 0u) return (DiagRefusal){ERROR_OUT_OF_RANGE, channel};
    if (pulse_us < DIAG_SERVO_MIN_US || pulse_us > DIAG_SERVO_MAX_US) {
        return (DiagRefusal){ERROR_OUT_OF_RANGE, pulse_us};
    }
    safety->pulse_us = pulse_us;
    return (DiagRefusal){0u, 0u};
}
