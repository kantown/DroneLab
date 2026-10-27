#include "diag/loop.h"
#include "unity.h"

#define CLOCK_HZ 100000000u

void setUp(void) {}

void tearDown(void) {}

static void test_period_busy_time_and_overruns_from_cycle_counts(void) {
    DiagLoop loop;
    diag_loop_init(&loop, CLOCK_HZ);
    /* Starts 2, 2 and 3 ms apart, across the counter's wrap; the last came a tick late. */
    uint32_t start = UINT32_MAX - 299999u;
    diag_loop_begin(&loop, start, 1u);
    diag_loop_end(&loop, start + 30000u);
    diag_loop_begin(&loop, start + 200000u, 1u);
    diag_loop_end(&loop, start + 250000u);
    diag_loop_begin(&loop, start + 400000u, 1u);
    diag_loop_end(&loop, start + 410000u);
    diag_loop_begin(&loop, start + 700000u, 2u);
    diag_loop_end(&loop, start + 720000u);

    DiagLoopReport report = diag_loop_report(&loop);
    TEST_ASSERT_EQUAL_UINT32(4u, report.steps);
    TEST_ASSERT_EQUAL_UINT32(2000000u, report.period_min_ns);
    TEST_ASSERT_EQUAL_UINT32(3000000u, report.period_max_ns);
    TEST_ASSERT_EQUAL_UINT32(2333330u, report.period_mean_ns);
    TEST_ASSERT_EQUAL_UINT32(500000u, report.busy_max_ns);
    TEST_ASSERT_EQUAL_UINT32(1u, report.overruns);

    diag_loop_begin(&loop, start + 900000u, 1u);
    diag_loop_end(&loop, start + 905000u);
    report = diag_loop_report(&loop);
    TEST_ASSERT_EQUAL_UINT32(5u, report.steps);
    TEST_ASSERT_EQUAL_UINT32(2000000u, report.period_min_ns);
    TEST_ASSERT_EQUAL_UINT32(2000000u, report.period_max_ns);
    TEST_ASSERT_EQUAL_UINT32(50000u, report.busy_max_ns);
    TEST_ASSERT_EQUAL_UINT32(1u, report.overruns);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_period_busy_time_and_overruns_from_cycle_counts);
    return UNITY_END();
}
