/*
 * can_protocol.h
 *
 * Application-level end-to-end protection for CAN frames (in the spirit of
 * AUTOSAR E2E profile 1): the last two bytes of every protected frame are
 *   [n]   message counter, +1 per frame for each CAN ID (wraps at 255)
 *   [n+1] CRC-8/SAE-J1850 over {ID high, ID low, payload..., counter}
 * Including the ID in the CRC detects frames delivered under the wrong ID.
 *
 * No HAL dependency: built for the target and for the host unit tests.
 */
#ifndef INC_CAN_PROTOCOL_H_
#define INC_CAN_PROTOCOL_H_

#include <stdbool.h>
#include <stdint.h>

#define CAN_MAX_DLC              (8U)
#define CANPROTO_OVERHEAD        (2U)   /* counter + CRC */
#define CANPROTO_MAX_PAYLOAD     (CAN_MAX_DLC - CANPROTO_OVERHEAD)

typedef struct {
    uint32_t id;               /* 11-bit standard identifier */
    uint8_t  dlc;
    uint8_t  data[CAN_MAX_DLC];
} CanFrame_t;

typedef enum {
    CANPROTO_OK = 0,
    CANPROTO_ERR_ID,
    CANPROTO_ERR_LENGTH,
    CANPROTO_ERR_CRC,
    CANPROTO_ERR_COUNTER_REPEAT,
    CANPROTO_ERR_COUNTER_JUMP
} CanProtoResult_t;

/* Receiver state for one CAN ID. */
typedef struct {
    uint32_t id;
    uint8_t  dlc;              /* expected DLC, payload + overhead */
    uint8_t  max_delta;        /* largest accepted counter step (>= 1) */
    bool     synced;           /* a valid counter has been seen */
    uint8_t  last_counter;
    uint32_t last_ok_ms;       /* time of last accepted frame (or init) */
} CanProtoRx_t;

/* Builds a protected frame. Returns false if len > CANPROTO_MAX_PAYLOAD. */
bool CanProto_Pack(uint32_t id, const uint8_t payload[], uint8_t len,
                   uint8_t counter, CanFrame_t *frame);

/* CRC over ID and the first len bytes of data (payload + counter). */
uint8_t CanProto_Crc(uint32_t id, const uint8_t data[], uint8_t len);

void CanProto_RxInit(CanProtoRx_t *rx, uint32_t id, uint8_t payload_len,
                     uint8_t max_delta, uint32_t now_ms);

/* Checks one received frame and updates the receiver state. */
CanProtoResult_t CanProto_RxCheck(CanProtoRx_t *rx, const CanFrame_t *frame,
                                  uint32_t now_ms);

/* True when no frame has been accepted for longer than timeout_ms. */
bool CanProto_RxIsStale(const CanProtoRx_t *rx, uint32_t now_ms,
                        uint32_t timeout_ms);

#endif /* INC_CAN_PROTOCOL_H_ */
