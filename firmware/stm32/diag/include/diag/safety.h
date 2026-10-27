#ifndef DIAG_SAFETY_H
#define DIAG_SAFETY_H

#include <stdbool.h>
#include <stdint.h>

#include "flight_core/contract.h"

#define DIAG_HEARTBEAT_TIMEOUT_US 500000u
/* The SG90's range. */
#define DIAG_SERVO_MIN_US 1000u
#define DIAG_SERVO_MAX_US 2000u

/* The bench's arming, heartbeat and servo output (MUST 8). Times are the board's µs clock, which wraps
   after 71.6 min: a heartbeat is aged by every step long before that, so a wrapped age never reads as
   fresh. */
typedef struct {
    BenchState state;
    DisarmReason disarm_reason;
    /* The last HEARTBEAT of any contract, and the last that carried this board's. */
    bool heartbeat_seen;
    uint32_t heartbeat_us;
    bool matched_seen;
    uint32_t matched_us;
    /* Whether the last HEARTBEAT carried this board's contract hash. */
    bool contract_match;
    /* 0 while the output is off. */
    uint32_t pulse_us;
} DiagSafety;

typedef struct {
    /* 0 when accepted. */
    ErrorCode code;
    uint32_t detail;
} DiagRefusal;

void diag_safety_init(DiagSafety *safety, bool after_watchdog_reset);

void diag_safety_heartbeat(DiagSafety *safety, uint32_t contract_hash, uint32_t now_us);

/* Each step, before the outputs are applied: disarms once the last matching HEARTBEAT is older than
   DIAG_HEARTBEAT_TIMEOUT_US. */
void diag_safety_step(DiagSafety *safety, uint32_t now_us);

/* A HEARTBEAT of any contract came within the timeout. */
bool diag_safety_heartbeat_fresh(const DiagSafety *safety, uint32_t now_us);

DiagRefusal diag_safety_arm(DiagSafety *safety, ArmMode mode, uint32_t now_us);

/* Under any contract, armed or not: the output goes off, and a disarm that changes the state records
   its reason. */
void diag_safety_disarm(DiagSafety *safety, DisarmReason reason);

DiagRefusal diag_safety_servo(DiagSafety *safety, uint32_t channel, uint32_t pulse_us);

#endif
