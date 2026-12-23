/*
 * node_messages.c
 *
 * @implements REQ-CAN-006 REQ-SAF-006
 */
#include "node_messages.h"
#include "app_config.h"

static void PutU16(uint8_t buf[], uint8_t pos, uint16_t value)
{
    buf[pos] = (uint8_t)(value >> 8U);
    buf[pos + 1U] = (uint8_t)(value & 0xFFU);
}

uint8_t NodeMsg_Build(const SensorData_t *sample, SafetyState_t state,
                      uint32_t faults, NodeTxCounters_t *ctr,
                      CanFrame_t out[NODE_MAX_FRAMES])
{
    uint8_t n = 0U;
    uint8_t payload[CANPROTO_MAX_PAYLOAD];
    uint8_t status;

    if ((state == SAFETY_STATE_NORMAL) && ((sample->valid & NODE_VALID_IMU) != 0U))
    {
        PutU16(payload, 0U, (uint16_t)sample->imu_x);
        PutU16(payload, 2U, (uint16_t)sample->imu_y);
        PutU16(payload, 4U, (uint16_t)sample->imu_z);
        (void)CanProto_Pack(APP_CAN_ID_IMU, payload, NODE_IMU_PAYLOAD_LEN,
                            ctr->imu, &out[n]);
        ctr->imu++;
        n++;
    }

    if (state == SAFETY_STATE_NORMAL)
    {
        PutU16(payload, 0U, sample->lidar_mm);
        PutU16(payload, 2U, sample->pot_value);
        status = (uint8_t)(sample->valid & (NODE_VALID_IMU | NODE_VALID_DIST | NODE_VALID_ADC));
    }
    else
    {
        PutU16(payload, 0U, NODE_INVALID_U16);
        PutU16(payload, 2U, NODE_INVALID_U16);
        status = (uint8_t)NODE_STATUS_SAFE;
    }
    payload[4] = status;
    payload[5] = (uint8_t)(faults & 0xFFUL);
    (void)CanProto_Pack(APP_CAN_ID_STATUS, payload, NODE_STATUS_PAYLOAD_LEN,
                        ctr->status, &out[n]);
    ctr->status++;
    n++;

    return n;
}
