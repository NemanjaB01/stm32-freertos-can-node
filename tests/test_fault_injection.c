/*
 * Host-level fault injection: the same injection hooks the firmware uses,
 * driven through the detection logic up to the safe-state decision and the
 * frames the node would put on the bus.
 */
#include "unity.h"
#include "app_config.h"
#include "can_protocol.h"
#include "fault_injection.h"
#include "node_messages.h"
#include "safety.h"
#include "task_monitor.h"

static Safety_t s;
static const SafetyConfig_t cfg = {
    .sensor_fail_limit    = APP_SENSOR_FAIL_LIMIT,
    .can_err_limit        = APP_CAN_RX_ERR_LIMIT,
    .data_timeout_ms      = APP_DATA_TIMEOUT_MS,
    .heartbeat_timeout_ms = APP_HEARTBEAT_TIMEOUT_MS,
    .heartbeat_required   = false,
};

void setUp(void)
{
    FaultInj_Clear(0xFFFFFFFFUL);
    Safety_Init(&s, &cfg, 0U);
}
void tearDown(void) {}

/* @verifies REQ-FI-001 */
static void test_injection_flags_set_toggle_clear(void)
{
    FaultInj_Set(FI_IMU_I2C);
    TEST_ASSERT_TRUE(FaultInj_IsActive(FI_IMU_I2C));
    FaultInj_Toggle(FI_CAN_RX_CORRUPT);
    TEST_ASSERT_EQUAL_HEX32(FI_IMU_I2C | FI_CAN_RX_CORRUPT, FaultInj_Active());
    FaultInj_Toggle(FI_CAN_RX_CORRUPT);
    FaultInj_Clear(FI_IMU_I2C);
    TEST_ASSERT_EQUAL_HEX32(0U, FaultInj_Active());
}

/* @verifies REQ-FI-001 REQ-SAF-001 REQ-SAF-006
 * Sensor task loop with the IMU "disconnected" from the bus. */
static void test_injected_i2c_fault_drives_node_into_safe_state(void)
{
    NodeTxCounters_t ctr = {0U, 0U};
    CanFrame_t out[NODE_MAX_FRAMES];
    SensorData_t sample = {0};
    uint32_t t = 0U;

    FaultInj_Set(FI_IMU_I2C);
    for (unsigned cycle = 0U; cycle < APP_SENSOR_FAIL_LIMIT; cycle++)
    {
        t += 130U;
        bool imu_ok = !FaultInj_IsActive(FI_IMU_I2C);   /* as in the sensor task */
        Safety_ReportSensor(&s, SAFETY_SENSOR_IMU, imu_ok, t);
        Safety_ReportSensor(&s, SAFETY_SENSOR_DIST, true, t);
        Safety_ReportSensor(&s, SAFETY_SENSOR_ADC, true, t);
        Safety_Evaluate(&s, t);
    }

    TEST_ASSERT_EQUAL(SAFETY_STATE_SAFE, Safety_GetState(&s));
    TEST_ASSERT_EQUAL_UINT8(1U, NodeMsg_Build(&sample, Safety_GetState(&s),
                                              Safety_GetFaults(&s), &ctr, out));
    TEST_ASSERT_EQUAL_UINT32(APP_CAN_ID_STATUS, out[0].id);
    TEST_ASSERT_EQUAL_HEX8(NODE_STATUS_SAFE, out[0].data[4]);
    TEST_ASSERT_EQUAL_HEX8(SAFETY_FAULT_IMU, out[0].data[5]);
}

/* @verifies REQ-FI-001 REQ-CAN-003 REQ-SAF-003
 * CAN RX task with every received heartbeat corrupted. */
static void test_injected_can_corruption_drives_node_into_safe_state(void)
{
    CanProtoRx_t rx;
    const uint8_t payload[NODE_HEARTBEAT_PAYLOAD_LEN] = {0U};
    uint32_t t = 0U;
    uint8_t counter = 0U;

    CanProto_RxInit(&rx, APP_CAN_ID_HEARTBEAT, NODE_HEARTBEAT_PAYLOAD_LEN,
                    APP_CAN_MAX_COUNTER_DELTA, 0U);

    /* healthy heartbeats first */
    for (int i = 0; i < 5; i++)
    {
        CanFrame_t f;
        t += 100U;
        TEST_ASSERT_TRUE(CanProto_Pack(APP_CAN_ID_HEARTBEAT, payload,
                                       NODE_HEARTBEAT_PAYLOAD_LEN, counter++, &f));
        Safety_ReportCanRx(&s, CanProto_RxCheck(&rx, &f, t) == CANPROTO_OK, t);
    }
    TEST_ASSERT_EQUAL(SAFETY_STATE_NORMAL, Safety_GetState(&s));

    FaultInj_Set(FI_CAN_RX_CORRUPT);
    for (unsigned i = 0U; i < APP_CAN_RX_ERR_LIMIT; i++)
    {
        CanFrame_t f;
        CanProtoResult_t r;
        t += 100U;
        TEST_ASSERT_TRUE(CanProto_Pack(APP_CAN_ID_HEARTBEAT, payload,
                                       NODE_HEARTBEAT_PAYLOAD_LEN, counter++, &f));
        if (FaultInj_IsActive(FI_CAN_RX_CORRUPT))
        {
            FaultInj_CorruptFrame(&f);
        }
        r = CanProto_RxCheck(&rx, &f, t);
        TEST_ASSERT_EQUAL(CANPROTO_ERR_CRC, r);
        Safety_ReportCanRx(&s, r == CANPROTO_OK, t);
    }

    TEST_ASSERT_EQUAL(SAFETY_STATE_SAFE, Safety_GetState(&s));
    TEST_ASSERT_EQUAL_HEX32(SAFETY_FAULT_CAN_RX, Safety_GetFaults(&s));
}

/* @verifies REQ-FI-001 REQ-CAN-003
 * Transmit-side corruption must be caught by any receiver of the node's frames. */
static void test_injected_tx_corruption_detected_by_receiver(void)
{
    NodeTxCounters_t ctr = {0U, 0U};
    CanFrame_t out[NODE_MAX_FRAMES];
    SensorData_t sample = {0};
    CanProtoRx_t rx;

    sample.valid = NODE_VALID_IMU | NODE_VALID_DIST | NODE_VALID_ADC;
    CanProto_RxInit(&rx, APP_CAN_ID_IMU, NODE_IMU_PAYLOAD_LEN, APP_CAN_MAX_COUNTER_DELTA, 0U);

    (void)NodeMsg_Build(&sample, SAFETY_STATE_NORMAL, 0U, &ctr, out);
    FaultInj_CorruptFrame(&out[0]);
    TEST_ASSERT_EQUAL(CANPROTO_ERR_CRC, CanProto_RxCheck(&rx, &out[0], 0U));
}

/* @verifies REQ-FI-001 REQ-WDG-003
 * Stalled comm task: its check-ins stop, the IWDG is no longer refreshed. */
static void test_injected_task_stall_stops_watchdog_refresh(void)
{
    TaskMon_t mon;
    unsigned refreshes = 0U;

    TaskMon_Init(&mon);
    for (uint8_t id = 0U; id < 4U; id++)
    {
        (void)TaskMon_Register(&mon, id);
    }

    FaultInj_Set(FI_TASK_STALL);
    for (int window = 0; window < 10; window++)
    {
        for (uint8_t id = 0U; id < 4U; id++)
        {
            bool stalled = (id == 1U) && FaultInj_IsActive(FI_TASK_STALL);
            if (!stalled)
            {
                TaskMon_CheckIn(&mon, id);
            }
        }
        if (TaskMon_EndWindow(&mon, NULL))
        {
            refreshes++;
        }
    }
    TEST_ASSERT_EQUAL_UINT(0U, refreshes);
}

static void test_corrupt_frame_ignores_empty_frame(void)
{
    CanFrame_t f = {0};
    FaultInj_CorruptFrame(&f);
    TEST_ASSERT_EQUAL_HEX8(0x00, f.data[0]);
    FaultInj_CorruptFrame(NULL);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_injection_flags_set_toggle_clear);
    RUN_TEST(test_injected_i2c_fault_drives_node_into_safe_state);
    RUN_TEST(test_injected_can_corruption_drives_node_into_safe_state);
    RUN_TEST(test_injected_tx_corruption_detected_by_receiver);
    RUN_TEST(test_injected_task_stall_stops_watchdog_refresh);
    RUN_TEST(test_corrupt_frame_ignores_empty_frame);
    return UNITY_END();
}
