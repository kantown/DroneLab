#include "diag/session.h"
#include "unity.h"

void setUp(void) {}

void tearDown(void) {}

static void test_the_same_unique_id_and_boot_count_give_the_same_id_and_a_new_boot_count_another(void) {
    const uint32_t unique_id[3] = {0x00360041u, 0x3133510Bu, 0x31373838u};
    uint32_t id = diag_session_id(unique_id, 7u, 0x1234u);
    TEST_ASSERT_EQUAL_UINT32(id, diag_session_id(unique_id, 7u, 0x1234u));
    TEST_ASSERT_NOT_EQUAL_UINT32(id, diag_session_id(unique_id, 8u, 0x1234u));
    TEST_ASSERT_NOT_EQUAL_UINT32(id, diag_session_id(unique_id, 7u, 0x1235u));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_the_same_unique_id_and_boot_count_give_the_same_id_and_a_new_boot_count_another);
    return UNITY_END();
}
