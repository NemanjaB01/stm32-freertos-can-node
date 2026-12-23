#include "unity.h"
#include "safety.h"

static Safety_t s;

static const SafetyConfig_t cfg = {
    .sensor_fail_limit    = 3U,
    .can_err_limit        = 3U,
    .data_timeout_ms      = 500U,
    .heartbeat_timeout_ms = 500U,
    .heartbeat_required   = false,
};

static void all_sensors_ok(uint32_t now)
{
    Safety_ReportSensor(&s, SAFETY_SENSOR_IMU, true, now);
    Safety_ReportSensor(&s, SAFETY_SENSOR_DIST, true, now);
    Safety_ReportSensor(&s, SAFETY_SENSOR_ADC, true, now);
}

void setUp(void)
{
    Safety_Init(&s, &cfg, 0U);
}
void tearDown(void) {}

static void test_starts_normal_without_faults(void)
{
    TEST_ASSERT_EQUAL(SAFETY_STATE_NORMAL, Safety_GetState(&s));
    TEST_ASSERT_EQUAL_HEX32(0U, Safety_GetFaults(&s));
}

/* @verifies REQ-SAF-001 */
static void test_two_failed_reads_tolerated(void)
{
    Safety_ReportSensor(&s, SAFETY_SENSOR_IMU, false, 100U);
    Safety_ReportSensor(&s, SAFETY_SENSOR_IMU, false, 200U);
    TEST_ASSERT_EQUAL(SAFETY_STATE_NORMAL, Safety_GetState(&s));
}

/* @verifies REQ-SAF-001 */
static void test_third_consecutive_failed_read_enters_safe_state(void)
{
    Safety_ReportSensor(&s, SAFETY_SENSOR_IMU, false, 100U);
    Safety_ReportSensor(&s, SAFETY_SENSOR_IMU, false, 200U);
    Safety_ReportSensor(&s, SAFETY_SENSOR_IMU, false, 300U);
    TEST_ASSERT_EQUAL(SAFETY_STATE_SAFE, Safety_GetState(&s));
    TEST_ASSERT_EQUAL_HEX32(SAFETY_FAULT_IMU, Safety_GetFaults(&s));
}

/* @verifies REQ-SAF-001 */
static void test_good_read_resets_failure_count(void)
{
    Safety_ReportSensor(&s, SAFETY_SENSOR_DIST, false, 100U);
    Safety_ReportSensor(&s, SAFETY_SENSOR_DIST, false, 200U);
    Safety_ReportSensor(&s, SAFETY_SENSOR_DIST, true, 300U);
    Safety_ReportSensor(&s, SAFETY_SENSOR_DIST, false, 400U);
    Safety_ReportSensor(&s, SAFETY_SENSOR_DIST, false, 500U);
    TEST_ASSERT_EQUAL(SAFETY_STATE_NORMAL, Safety_GetState(&s));
}

/* @verifies REQ-SAF-001 */
static void test_each_sensor_has_its_own_fault_bit(void)
{
    for (int i = 0; i < 3; i++)
    {
        Safety_ReportSensor(&s, SAFETY_SENSOR_ADC, false, 100U);
    }
    TEST_ASSERT_EQUAL_HEX32(SAFETY_FAULT_ADC, Safety_GetFaults(&s));
}

/* @verifies REQ-SAF-002 */
static void test_fresh_data_keeps_normal(void)
{
    for (uint32_t t = 100U; t <= 2000U; t += 100U)
    {
        all_sensors_ok(t);
        Safety_Evaluate(&s, t);
    }
    TEST_ASSERT_EQUAL(SAFETY_STATE_NORMAL, Safety_GetState(&s));
}

/* @verifies REQ-SAF-002 */
static void test_stale_sensor_data_enters_safe_state(void)
{
    all_sensors_ok(100U);
    Safety_Evaluate(&s, 600U);
    TEST_ASSERT_EQUAL(SAFETY_STATE_NORMAL, Safety_GetState(&s));
    Safety_Evaluate(&s, 601U);
    TEST_ASSERT_EQUAL(SAFETY_STATE_SAFE, Safety_GetState(&s));
    TEST_ASSERT_EQUAL_HEX32(SAFETY_FAULT_STALE_DATA, Safety_GetFaults(&s));
}

/* @verifies REQ-SAF-002 */
static void test_one_stale_sensor_is_enough(void)
{
    for (uint32_t t = 100U; t <= 700U; t += 100U)
    {
        Safety_ReportSensor(&s, SAFETY_SENSOR_IMU, true, t);
        Safety_ReportSensor(&s, SAFETY_SENSOR_ADC, true, t);
        /* distance sensor never reports */
        Safety_Evaluate(&s, t);
    }
    TEST_ASSERT_EQUAL(SAFETY_STATE_SAFE, Safety_GetState(&s));
}

/* @verifies REQ-SAF-003 */
static void test_three_rejected_can_frames_enter_safe_state(void)
{
    Safety_ReportCanRx(&s, false, 10U);
    Safety_ReportCanRx(&s, false, 20U);
    TEST_ASSERT_EQUAL(SAFETY_STATE_NORMAL, Safety_GetState(&s));
    Safety_ReportCanRx(&s, false, 30U);
    TEST_ASSERT_EQUAL(SAFETY_STATE_SAFE, Safety_GetState(&s));
    TEST_ASSERT_EQUAL_HEX32(SAFETY_FAULT_CAN_RX, Safety_GetFaults(&s));
}

/* @verifies REQ-SAF-003 */
static void test_valid_can_frame_resets_error_count(void)
{
    Safety_ReportCanRx(&s, false, 10U);
    Safety_ReportCanRx(&s, false, 20U);
    Safety_ReportCanRx(&s, true, 30U);
    Safety_ReportCanRx(&s, false, 40U);
    Safety_ReportCanRx(&s, false, 50U);
    TEST_ASSERT_EQUAL(SAFETY_STATE_NORMAL, Safety_GetState(&s));
}

/* @verifies REQ-SAF-004 */
static void test_missing_heartbeat_ignored_when_not_required(void)
{
    all_sensors_ok(5000U);
    Safety_Evaluate(&s, 5000U);
    TEST_ASSERT_EQUAL(SAFETY_STATE_NORMAL, Safety_GetState(&s));
}

/* @verifies REQ-SAF-004 */
static void test_heartbeat_timeout_enters_safe_state_when_required(void)
{
    SafetyConfig_t c = cfg;
    c.heartbeat_required = true;
    Safety_Init(&s, &c, 0U);

    Safety_ReportCanRx(&s, true, 400U);
    all_sensors_ok(900U);
    Safety_Evaluate(&s, 900U);
    TEST_ASSERT_EQUAL(SAFETY_STATE_NORMAL, Safety_GetState(&s));

    all_sensors_ok(901U);
    Safety_Evaluate(&s, 901U);
    TEST_ASSERT_EQUAL(SAFETY_STATE_SAFE, Safety_GetState(&s));
    TEST_ASSERT_EQUAL_HEX32(SAFETY_FAULT_HB_TIMEOUT, Safety_GetFaults(&s));
}

/* @verifies REQ-SAF-005 */
static void test_safe_state_is_latched(void)
{
    for (int i = 0; i < 3; i++)
    {
        Safety_ReportSensor(&s, SAFETY_SENSOR_IMU, false, 100U);
    }
    TEST_ASSERT_EQUAL(SAFETY_STATE_SAFE, Safety_GetState(&s));

    /* everything recovers: the state must not return to NORMAL */
    for (uint32_t t = 200U; t <= 3000U; t += 100U)
    {
        all_sensors_ok(t);
        Safety_ReportCanRx(&s, true, t);
        Safety_Evaluate(&s, t);
    }
    TEST_ASSERT_EQUAL(SAFETY_STATE_SAFE, Safety_GetState(&s));
    TEST_ASSERT_EQUAL_HEX32(SAFETY_FAULT_IMU, Safety_GetFaults(&s));
}

/* @verifies REQ-SAF-005 */
static void test_fault_bits_accumulate(void)
{
    for (int i = 0; i < 3; i++)
    {
        Safety_ReportSensor(&s, SAFETY_SENSOR_IMU, false, 100U);
        Safety_ReportCanRx(&s, false, 100U);
    }
    TEST_ASSERT_EQUAL_HEX32(SAFETY_FAULT_IMU | SAFETY_FAULT_CAN_RX, Safety_GetFaults(&s));
}

static void test_failure_counter_saturates(void)
{
    for (int i = 0; i < 1000; i++)
    {
        Safety_ReportSensor(&s, SAFETY_SENSOR_IMU, false, 100U);
    }
    TEST_ASSERT_EQUAL_UINT8(UINT8_MAX, s.sensor_fail_cnt[SAFETY_SENSOR_IMU]);
}

static void test_can_error_counter_saturates(void)
{
    for (int i = 0; i < 1000; i++)
    {
        Safety_ReportCanRx(&s, false, 100U);
    }
    TEST_ASSERT_EQUAL_UINT8(UINT8_MAX, s.can_err_cnt);
}

static void test_out_of_range_sensor_ignored(void)
{
    for (int i = 0; i < 5; i++)
    {
        Safety_ReportSensor(&s, SAFETY_SENSOR_COUNT, false, 100U);
    }
    TEST_ASSERT_EQUAL(SAFETY_STATE_NORMAL, Safety_GetState(&s));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_starts_normal_without_faults);
    RUN_TEST(test_two_failed_reads_tolerated);
    RUN_TEST(test_third_consecutive_failed_read_enters_safe_state);
    RUN_TEST(test_good_read_resets_failure_count);
    RUN_TEST(test_each_sensor_has_its_own_fault_bit);
    RUN_TEST(test_fresh_data_keeps_normal);
    RUN_TEST(test_stale_sensor_data_enters_safe_state);
    RUN_TEST(test_one_stale_sensor_is_enough);
    RUN_TEST(test_three_rejected_can_frames_enter_safe_state);
    RUN_TEST(test_valid_can_frame_resets_error_count);
    RUN_TEST(test_missing_heartbeat_ignored_when_not_required);
    RUN_TEST(test_heartbeat_timeout_enters_safe_state_when_required);
    RUN_TEST(test_safe_state_is_latched);
    RUN_TEST(test_fault_bits_accumulate);
    RUN_TEST(test_failure_counter_saturates);
    RUN_TEST(test_can_error_counter_saturates);
    RUN_TEST(test_out_of_range_sensor_ignored);
    return UNITY_END();
}
