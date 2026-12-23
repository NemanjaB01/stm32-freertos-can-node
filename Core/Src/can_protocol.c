/*
 * can_protocol.c
 *
 * @implements REQ-CAN-001 REQ-CAN-002 REQ-CAN-003 REQ-CAN-004 REQ-CAN-005
 */
#include <stddef.h>

#include "can_protocol.h"
#include "crc8.h"

#define CAN_STD_ID_MASK   (0x7FFUL)
#define CRC_BUF_LEN       (2U + CAN_MAX_DLC)

uint8_t CanProto_Crc(uint32_t id, const uint8_t data[], uint8_t len)
{
    uint8_t buf[CRC_BUF_LEN];
    uint8_t n = len;
    uint32_t std_id = id & CAN_STD_ID_MASK;

    if (n > (CAN_MAX_DLC - 1U))
    {
        n = CAN_MAX_DLC - 1U;
    }

    buf[0] = (uint8_t)(std_id >> 8U);
    buf[1] = (uint8_t)(std_id & 0xFFUL);
    for (uint8_t i = 0U; i < n; i++)
    {
        buf[2U + i] = data[i];
    }

    return Crc8_Compute(buf, (size_t)n + 2U);
}

bool CanProto_Pack(uint32_t id, const uint8_t payload[], uint8_t len,
                   uint8_t counter, CanFrame_t *frame)
{
    bool ok = false;

    if ((frame != NULL) && (len <= CANPROTO_MAX_PAYLOAD))
    {
        frame->id = id & CAN_STD_ID_MASK;
        for (uint8_t i = 0U; i < len; i++)
        {
            frame->data[i] = payload[i];
        }
        frame->data[len] = counter;
        frame->data[len + 1U] = CanProto_Crc(frame->id, frame->data, (uint8_t)(len + 1U));
        frame->dlc = (uint8_t)(len + CANPROTO_OVERHEAD);
        ok = true;
    }

    return ok;
}

void CanProto_RxInit(CanProtoRx_t *rx, uint32_t id, uint8_t payload_len,
                     uint8_t max_delta, uint32_t now_ms)
{
    rx->id = id & CAN_STD_ID_MASK;
    rx->dlc = (uint8_t)(payload_len + CANPROTO_OVERHEAD);
    rx->max_delta = (max_delta == 0U) ? 1U : max_delta;
    rx->synced = false;
    rx->last_counter = 0U;
    rx->last_ok_ms = now_ms;
}

CanProtoResult_t CanProto_RxCheck(CanProtoRx_t *rx, const CanFrame_t *frame,
                                  uint32_t now_ms)
{
    CanProtoResult_t result = CANPROTO_OK;

    if ((frame->id & CAN_STD_ID_MASK) != rx->id)
    {
        result = CANPROTO_ERR_ID;
    }
    else if ((frame->dlc != rx->dlc) || (frame->dlc < CANPROTO_OVERHEAD) ||
             (frame->dlc > CAN_MAX_DLC))
    {
        result = CANPROTO_ERR_LENGTH;
    }
    else
    {
        uint8_t crc_pos = (uint8_t)(frame->dlc - 1U);
        uint8_t ctr_pos = (uint8_t)(frame->dlc - 2U);
        uint8_t counter = frame->data[ctr_pos];

        if (CanProto_Crc(frame->id, frame->data, crc_pos) != frame->data[crc_pos])
        {
            result = CANPROTO_ERR_CRC;
        }
        else if (rx->synced)
        {
            uint8_t delta = (uint8_t)(counter - rx->last_counter);

            if (delta == 0U)
            {
                result = CANPROTO_ERR_COUNTER_REPEAT;
            }
            else if (delta > rx->max_delta)
            {
                /* Resynchronise on the new counter so that one jump costs one
                 * rejected frame, not a permanent error. */
                rx->last_counter = counter;
                result = CANPROTO_ERR_COUNTER_JUMP;
            }
            else
            {
                rx->last_counter = counter;
            }
        }
        else
        {
            rx->synced = true;
            rx->last_counter = counter;
        }
    }

    if (result == CANPROTO_OK)
    {
        rx->last_ok_ms = now_ms;
    }

    return result;
}

bool CanProto_RxIsStale(const CanProtoRx_t *rx, uint32_t now_ms,
                        uint32_t timeout_ms)
{
    /* Unsigned subtraction is wrap-safe for the 32-bit millisecond tick. */
    return (uint32_t)(now_ms - rx->last_ok_ms) > timeout_ms;
}
