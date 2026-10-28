#ifndef DIAG_SAFETY_H
#define DIAG_SAFETY_H

#include <stdbool.h>
#include <stdint.h>

#include "flight_core/contract.h"
#include "safety/safety.h"

#define DIAG_HEARTBEAT_TIMEOUT_US SAFETY_HEARTBEAT_TIMEOUT_US
/* The SG90's range. */
#define DIAG_SERVO_MIN_US 1000u
#define DIAG_SERVO_MAX_US 2000u

/* The bench's servo output on top of the shared gate, which arms in ARM_MODE_BENCH only. */
typedef struct {
    SafetyGate gate;
    /* 0 while the output is off. */
    uint32_t pulse_us;
} DiagSafety;

typedef SafetyRefusal DiagRefusal;

void diag_safety_init(DiagSafety *safety, bool after_watchdog_reset);

void diag_safety_heartbeat(DiagSafety *safety, uint32_t contract_hash, uint32_t now_us);

/* Each step, before the outputs are applied: disarms once the last matching HEARTBEAT is older than
   DIAG_HEARTBEAT_TIMEOUT_US. */
void diag_safety_step(DiagSafety *safety, uint32_t now_us);

/* A HEARTBEAT of any contract came within the timeout. */
bool diag_safety_heartbeat_fresh(const DiagSafety *safety, uint32_t now_us);

BenchState diag_safety_state(const DiagSafety *safety);

DiagRefusal diag_safety_arm(DiagSafety *safety, ArmMode mode, uint32_t now_us);

/* Under any contract, armed or not: the output goes off, and a disarm that changes the state records
   its reason. */
void diag_safety_disarm(DiagSafety *safety, DisarmReason reason);

DiagRefusal diag_safety_servo(DiagSafety *safety, uint32_t channel, uint32_t pulse_us);

#endif
