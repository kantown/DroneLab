#include "bench.h"
#include "unity.h"

static Bench bench;

void setUp(void) {
    bench_init(&bench, RESET_CAUSE_POWER);
}

void tearDown(void) {}

static void start_imu(uint32_t rate_hz) {
    bench_run(&bench, BENCH_COPY_FRAMES);
    bench_heartbeat(&bench, CONTRACT_HASH);
    bench_imu_stream(&bench, rate_hz);
    bench_step(&bench);
    memset(bench.totals, 0, sizeof bench.totals);
}

static void test_log_start_comes_first_then_the_description_and_device_info(void) {
    uint8_t description[BENCH_DESCRIPTION_LENGTH];
    uint32_t types[BENCH_COPY_FRAMES];
    for (uint32_t i = 0; i < BENCH_COPY_FRAMES; i++) {
        if (i == 1u) {
            /* A step whose send ring is short writes nothing and spends no sequence number. */
            bench.tx_room = 100u;
            bench_step(&bench);
            TEST_ASSERT_EQUAL_UINT32(0u, bench.frame_count);
            bench.tx_room = DIAG_STEP_BYTES_MAX;
        }
        bench_step(&bench);
        TEST_ASSERT_EQUAL_UINT32(1u, bench.frame_count);
        const BoardFrame *frame = &bench.frames[0];
        TEST_ASSERT_EQUAL_UINT32(i, frame->sequence);
        types[i] = frame->type;
        if (frame->type == MESSAGE_TYPE_SCHEMA) {
            SchemaChunk chunk;
            memcpy(&chunk, frame->payload, sizeof chunk);
            TEST_ASSERT_EQUAL_UINT32(BENCH_DESCRIPTION_LENGTH, chunk.total_length);
            TEST_ASSERT_EQUAL_UINT32((i - 1u) * FRAME_SCHEMA_CHUNK_MAX, chunk.offset);
            memcpy(description + chunk.offset, frame->payload + sizeof chunk, frame->length - sizeof chunk);
        } else if (frame->type == MESSAGE_TYPE_LOG_START) {
            LogStart start;
            memcpy(&start, frame->payload, sizeof start);
            TEST_ASSERT_EQUAL_UINT32(CORE_PLATFORM_STM32, start.platform);
            TEST_ASSERT_EQUAL_UINT32(LOG_SOURCE_BENCH, start.source);
            TEST_ASSERT_EQUAL_UINT32(BENCH_SESSION_ID, start.session_id);
            TEST_ASSERT_EQUAL_UINT32(CONTRACT_HASH, start.contract_hash);
            TEST_ASSERT_EQUAL_UINT32(0xC0DE0001u, start.core_id);
            TEST_ASSERT_EQUAL_UINT32(0x5011CE02u, start.source_id);
            TEST_ASSERT_EQUAL_FLOAT(0.002f, start.control_dt_s);
        } else if (frame->type == MESSAGE_TYPE_DEVICE_INFO) {
            DeviceInfo info;
            memcpy(&info, frame->payload, sizeof info);
            TEST_ASSERT_EQUAL_UINT32(BOARD_NUCLEO_F411RE, info.board);
            TEST_ASSERT_EQUAL_UINT32(4u, info.boot_count);
            TEST_ASSERT_EQUAL_UINT32(DIAG_LOOP_HZ, info.loop_rate_hz);
            TEST_ASSERT_EQUAL_UINT32(DIAG_SERVO_MIN_US, info.servo_min_us);
            TEST_ASSERT_EQUAL_UINT32(DIAG_SERVO_MAX_US, info.servo_max_us);
        }
    }
    const uint32_t expected[BENCH_COPY_FRAMES] = {MESSAGE_TYPE_LOG_START, MESSAGE_TYPE_SCHEMA, MESSAGE_TYPE_SCHEMA,
                                                  MESSAGE_TYPE_SCHEMA, MESSAGE_TYPE_DEVICE_INFO};
    TEST_ASSERT_EQUAL_UINT32_ARRAY(expected, types, BENCH_COPY_FRAMES);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(bench.description, description, BENCH_DESCRIPTION_LENGTH);
}

static void test_header_copies_come_every_10_s_and_on_header_request(void) {
    bench_run(&bench, DIAG_HEADER_EVERY_STEPS);
    TEST_ASSERT_EQUAL_UINT32(1u, bench.totals[MESSAGE_TYPE_LOG_START]);
    bench_step(&bench);
    TEST_ASSERT_NOT_NULL(bench_find(&bench, MESSAGE_TYPE_LOG_START));
    bench_run(&bench, BENCH_COPY_FRAMES + 10u);
    TEST_ASSERT_EQUAL_UINT32(2u, bench.totals[MESSAGE_TYPE_LOG_START]);
    TEST_ASSERT_EQUAL_UINT32(2u, bench.totals[MESSAGE_TYPE_DEVICE_INFO]);

    bench_send(&bench, MESSAGE_TYPE_HEADER_REQUEST, NULL, 0u);
    bench_step(&bench);
    TEST_ASSERT_NOT_NULL(bench_find(&bench, MESSAGE_TYPE_LOG_START));
}

static void test_status_comes_at_10_hz_and_imu_samples_at_the_requested_rate(void) {
    start_imu(100u);
    bench_run(&bench, DIAG_LOOP_HZ);
    TEST_ASSERT_EQUAL_UINT32(10u, bench.totals[MESSAGE_TYPE_DIAG_STATUS]);
    TEST_ASSERT_EQUAL_UINT32(100u, bench.totals[MESSAGE_TYPE_IMU_SAMPLE]);

    uint32_t sequence = bench_imu_stream(&bench, 30u);
    bench_step(&bench);
    ErrorReport error = bench_error(&bench);
    TEST_ASSERT_EQUAL_UINT32(ERROR_OUT_OF_RANGE, error.code);
    TEST_ASSERT_EQUAL_UINT32(sequence, error.sequence);
    TEST_ASSERT_EQUAL_UINT32(30u, error.detail);
    TEST_ASSERT_EQUAL_UINT32(100u, bench.core.imu_rate_hz);

    bench_imu_stream(&bench, 500u);
    bench_step(&bench);
    memset(bench.totals, 0, sizeof bench.totals);
    bench_run(&bench, DIAG_LOOP_HZ);
    TEST_ASSERT_EQUAL_UINT32(500u, bench.totals[MESSAGE_TYPE_IMU_SAMPLE]);

    bench_imu_stream(&bench, 0u);
    bench_step(&bench);
    memset(bench.totals, 0, sizeof bench.totals);
    bench_run(&bench, DIAG_LOOP_HZ);
    TEST_ASSERT_EQUAL_UINT32(0u, bench.totals[MESSAGE_TYPE_IMU_SAMPLE]);
}

static void test_a_header_copy_goes_one_frame_per_step_and_nothing_interleaves(void) {
    start_imu(500u);
    uint32_t sequence = bench.frames[bench.frame_count - 1u].sequence;
    bench_send(&bench, MESSAGE_TYPE_HEADER_REQUEST, NULL, 0u);
    for (uint32_t i = 0; i < BENCH_COPY_FRAMES; i++) {
        if (i == 1u) bench_send(&bench, 0x7Fu, NULL, 0u);
        bench_step(&bench);
        TEST_ASSERT_EQUAL_UINT32(1u, bench.frame_count);
        TEST_ASSERT_EQUAL_UINT32(++sequence, bench.frames[0].sequence);
    }
    TEST_ASSERT_EQUAL_UINT32(MESSAGE_TYPE_DEVICE_INFO, bench.frames[0].type);

    bench_step(&bench);
    TEST_ASSERT_EQUAL_UINT32(BENCH_COPY_FRAMES + 2u, bench.frame_count);
    TEST_ASSERT_EQUAL_UINT32(MESSAGE_TYPE_ERROR, bench.frames[1].type);
    for (uint32_t i = 0; i < bench.frame_count; i++) TEST_ASSERT_EQUAL_UINT32(++sequence, bench.frames[i].sequence);
}

static void test_when_the_send_buffer_is_full_imu_samples_drop_first(void) {
    start_imu(500u);
    uint32_t first_step = bench.core.step;
    bench.tx_room = 0u;
    bench_send(&bench, 0x7Fu, NULL, 0u);
    bench_run(&bench, 3u * DIAG_PENDING_CAPACITY);
    TEST_ASSERT_EQUAL_UINT32(0u, bench.frame_count);

    bench.tx_room = DIAG_STEP_BYTES_MAX;
    bench_step(&bench);
    TEST_ASSERT_EQUAL_UINT32(MESSAGE_TYPE_ERROR, bench.frames[0].type);
    uint32_t statuses_due = 0u;
    for (uint32_t step = first_step; step < bench.core.step; step++) {
        if (step % DIAG_STATUS_EVERY_STEPS == 0u) statuses_due++;
    }
    TEST_ASSERT_EQUAL_UINT32(statuses_due, bench.totals[MESSAGE_TYPE_DIAG_STATUS]);

    do {
        bench_step(&bench);
    } while (bench_find(&bench, MESSAGE_TYPE_DIAG_STATUS) == NULL);
    DiagStatus status;
    memcpy(&status, bench_find(&bench, MESSAGE_TYPE_DIAG_STATUS)->payload, sizeof status);
    uint32_t samples = bench.core.step - first_step;
    TEST_ASSERT_TRUE(status.frames_dropped > 0u);
    TEST_ASSERT_EQUAL_UINT32(samples - bench.totals[MESSAGE_TYPE_IMU_SAMPLE], status.frames_dropped);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_log_start_comes_first_then_the_description_and_device_info);
    RUN_TEST(test_header_copies_come_every_10_s_and_on_header_request);
    RUN_TEST(test_status_comes_at_10_hz_and_imu_samples_at_the_requested_rate);
    RUN_TEST(test_a_header_copy_goes_one_frame_per_step_and_nothing_interleaves);
    RUN_TEST(test_when_the_send_buffer_is_full_imu_samples_drop_first);
    return UNITY_END();
}
