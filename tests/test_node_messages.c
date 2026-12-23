#include "unity.h"
#include "node_messages.h"
#include "app_config.h"

static NodeTxCounters_t ctr;
static CanFrame_t out[NODE_MAX_FRAMES];
static SensorData_t sample;

void setUp(void)
{
    ctr.imu = 0U;
    ctr.status = 0U;
    sample.imu_x = -2;
    sample.imu_y = 0x1234;
    sample.imu_z = 300;
    sample.lidar_mm = 0x0456;
    sample.pot_value = 0x0FFF;
    sample.valid = NODE_VALID_IMU | NODE_VALID_DIST | NODE_VALID_ADC;
    sample.sample_cycles = 0U;
}
void tearDown(void) {}

static void assert_frame_protected(const CanFrame_t *f)
{
    CanProtoRx_t rx;
    CanProto_RxInit(&rx, f->id, (uint8_t)(f->dlc - CANPROTO_OVERHEAD), 1U, 0U);
    TEST_ASSERT_EQUAL(CANPROTO_OK, CanProto_RxCheck(&rx, f, 0U));
}

/* @verifies REQ-CAN-006 */
static void test_normal_sample_produces_imu_and_status_frames(void)
{
    TEST_ASSERT_EQUAL_UINT8(2U, NodeMsg_Build(&sample, SAFETY_STATE_NORMAL, 0U, &ctr, out));

    TEST_ASSERT_EQUAL_UINT32(APP_CAN_ID_IMU, out[0].id);
    TEST_ASSERT_EQUAL_UINT8(8U, out[0].dlc);
    TEST_ASSERT_EQUAL_HEX8(0xFF, out[0].data[0]);   /* -2 big endian */
    TEST_ASSERT_EQUAL_HEX8(0xFE, out[0].data[1]);
    TEST_ASSERT_EQUAL_HEX8(0x12, out[0].data[2]);
    TEST_ASSERT_EQUAL_HEX8(0x34, out[0].data[3]);
    TEST_ASSERT_EQUAL_HEX8(0x01, out[0].data[4]);
    TEST_ASSERT_EQUAL_HEX8(0x2C, out[0].data[5]);
    assert_frame_protected(&out[0]);

    TEST_ASSERT_EQUAL_UINT32(APP_CAN_ID_STATUS, out[1].id);
    TEST_ASSERT_EQUAL_UINT8(8U, out[1].dlc);
    TEST_ASSERT_EQUAL_HEX8(0x04, out[1].data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x56, out[1].data[1]);
    TEST_ASSERT_EQUAL_HEX8(0x0F, out[1].data[2]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, out[1].data[3]);
    TEST_ASSERT_EQUAL_HEX8(0x07, out[1].data[4]);   /* all valid, not safe */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[1].data[5]);
    assert_frame_protected(&out[1]);
}

/* @verifies REQ-CAN-002 */
static void test_counters_advance_per_id(void)
{
    (void)NodeMsg_Build(&sample, SAFETY_STATE_NORMAL, 0U, &ctr, out);
    TEST_ASSERT_EQUAL_UINT8(0U, out[0].data[6]);
    TEST_ASSERT_EQUAL_UINT8(0U, out[1].data[6]);
    (void)NodeMsg_Build(&sample, SAFETY_STATE_NORMAL, 0U, &ctr, out);
    TEST_ASSERT_EQUAL_UINT8(1U, out[0].data[6]);
    TEST_ASSERT_EQUAL_UINT8(1U, out[1].data[6]);
}

/* @verifies REQ-CAN-006 */
static void test_invalid_imu_sample_is_not_sent(void)
{
    sample.valid = NODE_VALID_DIST | NODE_VALID_ADC;
    TEST_ASSERT_EQUAL_UINT8(1U, NodeMsg_Build(&sample, SAFETY_STATE_NORMAL, 0U, &ctr, out));
    TEST_ASSERT_EQUAL_UINT32(APP_CAN_ID_STATUS, out[0].id);
    TEST_ASSERT_EQUAL_HEX8(0x06, out[0].data[4]);
    TEST_ASSERT_EQUAL_UINT8(0U, ctr.imu);
}

/* @verifies REQ-SAF-006 */
static void test_safe_state_sends_only_status_with_safe_flag(void)
{
    TEST_ASSERT_EQUAL_UINT8(1U, NodeMsg_Build(&sample, SAFETY_STATE_SAFE,
                                              SAFETY_FAULT_IMU | SAFETY_FAULT_STALE_DATA,
                                              &ctr, out));
    TEST_ASSERT_EQUAL_UINT32(APP_CAN_ID_STATUS, out[0].id);
    TEST_ASSERT_EQUAL_HEX8(0xFF, out[0].data[0]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, out[0].data[1]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, out[0].data[2]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, out[0].data[3]);
    TEST_ASSERT_EQUAL_HEX8(NODE_STATUS_SAFE, out[0].data[4]);
    TEST_ASSERT_EQUAL_HEX8(0x09, out[0].data[5]);
    assert_frame_protected(&out[0]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_normal_sample_produces_imu_and_status_frames);
    RUN_TEST(test_counters_advance_per_id);
    RUN_TEST(test_invalid_imu_sample_is_not_sent);
    RUN_TEST(test_safe_state_sends_only_status_with_safe_flag);
    return UNITY_END();
}
