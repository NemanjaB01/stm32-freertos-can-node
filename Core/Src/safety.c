/*
 * safety.c
 *
 * @implements REQ-SAF-001 REQ-SAF-002 REQ-SAF-003 REQ-SAF-004 REQ-SAF-005
 */
#include "safety.h"

static void Safety_Raise(Safety_t *s, uint32_t fault)
{
    s->faults |= fault;
    s->state = SAFETY_STATE_SAFE;   /* latched: nothing clears it but reset */
}

static bool Safety_Expired(uint32_t now_ms, uint32_t since_ms, uint32_t timeout_ms)
{
    return (uint32_t)(now_ms - since_ms) > timeout_ms;
}

void Safety_Init(Safety_t *s, const SafetyConfig_t *cfg, uint32_t now_ms)
{
    s->cfg = *cfg;
    s->state = SAFETY_STATE_NORMAL;
    s->faults = 0UL;
    for (uint8_t i = 0U; i < (uint8_t)SAFETY_SENSOR_COUNT; i++)
    {
        s->sensor_fail_cnt[i] = 0U;
        s->sensor_last_ok_ms[i] = now_ms;
    }
    s->can_err_cnt = 0U;
    s->hb_last_ok_ms = now_ms;
}

void Safety_ReportSensor(Safety_t *s, SafetySensor_t sensor, bool ok, uint32_t now_ms)
{
    static const uint32_t k_sensor_fault[SAFETY_SENSOR_COUNT] = {
        SAFETY_FAULT_IMU, SAFETY_FAULT_DIST, SAFETY_FAULT_ADC
    };

    if (sensor < SAFETY_SENSOR_COUNT)
    {
        uint8_t idx = (uint8_t)sensor;

        if (ok)
        {
            s->sensor_fail_cnt[idx] = 0U;
            s->sensor_last_ok_ms[idx] = now_ms;
        }
        else
        {
            if (s->sensor_fail_cnt[idx] < UINT8_MAX)
            {
                s->sensor_fail_cnt[idx]++;
            }
            if (s->sensor_fail_cnt[idx] >= s->cfg.sensor_fail_limit)
            {
                Safety_Raise(s, k_sensor_fault[idx]);
            }
        }
    }
}

void Safety_ReportCanRx(Safety_t *s, bool frame_ok, uint32_t now_ms)
{
    if (frame_ok)
    {
        s->can_err_cnt = 0U;
        s->hb_last_ok_ms = now_ms;
    }
    else
    {
        if (s->can_err_cnt < UINT8_MAX)
        {
            s->can_err_cnt++;
        }
        if (s->can_err_cnt >= s->cfg.can_err_limit)
        {
            Safety_Raise(s, SAFETY_FAULT_CAN_RX);
        }
    }
}

void Safety_Evaluate(Safety_t *s, uint32_t now_ms)
{
    for (uint8_t i = 0U; i < (uint8_t)SAFETY_SENSOR_COUNT; i++)
    {
        if (Safety_Expired(now_ms, s->sensor_last_ok_ms[i], s->cfg.data_timeout_ms))
        {
            Safety_Raise(s, SAFETY_FAULT_STALE_DATA);
        }
    }

    if (s->cfg.heartbeat_required &&
        Safety_Expired(now_ms, s->hb_last_ok_ms, s->cfg.heartbeat_timeout_ms))
    {
        Safety_Raise(s, SAFETY_FAULT_HB_TIMEOUT);
    }
}

SafetyState_t Safety_GetState(const Safety_t *s)
{
    return s->state;
}

uint32_t Safety_GetFaults(const Safety_t *s)
{
    return s->faults;
}
