#include "safety/safety.h"
#include "unity.h"

#define HIL_MODES ((1u << ARM_MODE_HIL_LOCKSTEP) | (1u << ARM_MODE_HIL_REAL_TIME))

static SafetyGate gate;

void setUp(void) {
    safety_init(&gate, HIL_MODES, false);
}

void tearDown(void) {}

static void test_boot_is_disarmed_with_its_reason(void) {
    TEST_ASSERT_EQUAL_UINT32(0u, gate.mode);
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_BOOT, gate.disarm_reason);
    safety_init(&gate, HIL_MODES, true);
    TEST_ASSERT_EQUAL_UINT32(0u, gate.mode);
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_WATCHDOG_RESET, gate.disarm_reason);
}

static void test_arm_takes_only_its_modes_and_only_with_a_fresh_matching_heartbeat(void) {
    TEST_ASSERT_EQUAL_UINT32(ERROR_NO_HEARTBEAT, safety_arm(&gate, ARM_MODE_HIL_LOCKSTEP, 0u).code);
    safety_heartbeat(&gate, CONTRACT_HASH ^ 1u, 0u);
    TEST_ASSERT_EQUAL_UINT32(ERROR_NO_HEARTBEAT, safety_arm(&gate, ARM_MODE_HIL_LOCKSTEP, 0u).code);
    /* The last heartbeat decides the contract, however recent the matching one before it. */
    safety_heartbeat(&gate, CONTRACT_HASH, 1000u);
    safety_heartbeat(&gate, CONTRACT_HASH ^ 1u, 2000u);
    TEST_ASSERT_EQUAL_UINT32(ERROR_NO_HEARTBEAT, safety_arm(&gate, ARM_MODE_HIL_LOCKSTEP, 2000u).code);

    safety_heartbeat(&gate, CONTRACT_HASH, 10000u);
    /* 34 shifts as 2 on most hosts, so only the range check refuses it. */
    const ArmMode others[] = {0u, ARM_MODE_BENCH, 4u, 34u};
    for (uint32_t i = 0; i < 4u; i++) {
        SafetyRefusal refusal = safety_arm(&gate, others[i], 10000u);
        TEST_ASSERT_EQUAL_UINT32(ERROR_OUT_OF_RANGE, refusal.code);
        TEST_ASSERT_EQUAL_UINT32(others[i], refusal.detail);
    }
    TEST_ASSERT_EQUAL_UINT32(ERROR_NO_HEARTBEAT,
                             safety_arm(&gate, ARM_MODE_HIL_LOCKSTEP, 10000u + SAFETY_HEARTBEAT_TIMEOUT_US + 1u).code);
    TEST_ASSERT_EQUAL_UINT32(0u, gate.mode);

    TEST_ASSERT_EQUAL_UINT32(0u, safety_arm(&gate, ARM_MODE_HIL_LOCKSTEP, 10000u + SAFETY_HEARTBEAT_TIMEOUT_US).code);
    TEST_ASSERT_EQUAL_UINT32(ARM_MODE_HIL_LOCKSTEP, gate.mode);
    TEST_ASSERT_EQUAL_UINT32(ERROR_OUT_OF_RANGE, safety_arm(&gate, ARM_MODE_HIL_REAL_TIME, 10000u).code);
    TEST_ASSERT_EQUAL_UINT32(ARM_MODE_HIL_LOCKSTEP, gate.mode);
    TEST_ASSERT_EQUAL_UINT32(0u, safety_arm(&gate, ARM_MODE_HIL_LOCKSTEP, 10000u).code);
}

static void test_heartbeat_loss_disarms_and_a_resumed_heartbeat_does_not_rearm(void) {
    safety_heartbeat(&gate, CONTRACT_HASH, 0u);
    TEST_ASSERT_EQUAL_UINT32(0u, safety_arm(&gate, ARM_MODE_HIL_LOCKSTEP, 0u).code);
    /* Another contract's heartbeats keep the link alive, not the arming. */
    safety_heartbeat(&gate, CONTRACT_HASH ^ 1u, 400000u);
    safety_step(&gate, SAFETY_HEARTBEAT_TIMEOUT_US);
    TEST_ASSERT_EQUAL_UINT32(ARM_MODE_HIL_LOCKSTEP, gate.mode);
    safety_step(&gate, SAFETY_HEARTBEAT_TIMEOUT_US + 1u);
    TEST_ASSERT_EQUAL_UINT32(0u, gate.mode);
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_HEARTBEAT_LOST, gate.disarm_reason);
    TEST_ASSERT_TRUE(safety_heartbeat_fresh(&gate, SAFETY_HEARTBEAT_TIMEOUT_US + 1u));

    safety_heartbeat(&gate, CONTRACT_HASH, 600000u);
    safety_step(&gate, 600000u);
    TEST_ASSERT_EQUAL_UINT32(0u, gate.mode);
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_HEARTBEAT_LOST, gate.disarm_reason);
}

static void test_a_disarm_records_its_reason_only_when_it_disarms(void) {
    safety_heartbeat(&gate, CONTRACT_HASH, 0u);
    TEST_ASSERT_EQUAL_UINT32(0u, safety_arm(&gate, ARM_MODE_HIL_REAL_TIME, 0u).code);
    safety_disarm(&gate, DISARM_REASON_HOST);
    TEST_ASSERT_EQUAL_UINT32(0u, gate.mode);
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_HOST, gate.disarm_reason);
    safety_disarm(&gate, DISARM_REASON_BUTTON);
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_HOST, gate.disarm_reason);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_boot_is_disarmed_with_its_reason);
    RUN_TEST(test_arm_takes_only_its_modes_and_only_with_a_fresh_matching_heartbeat);
    RUN_TEST(test_heartbeat_loss_disarms_and_a_resumed_heartbeat_does_not_rearm);
    RUN_TEST(test_a_disarm_records_its_reason_only_when_it_disarms);
    return UNITY_END();
}
