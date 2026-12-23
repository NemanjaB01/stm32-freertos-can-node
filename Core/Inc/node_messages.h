/*
 * node_messages.h
 *
 * The node's CAN interface (see docs/design.md, "CAN interface"):
 *
 *   0x100 IMU     (node -> bus, DLC 8)
 *     x_hi x_lo y_hi y_lo z_hi z_lo counter crc
 *   0x101 STATUS  (node -> bus, DLC 8)
 *     dist_hi dist_lo pot_hi pot_lo status faults counter crc
 *     status: bit0 IMU valid, bit1 distance valid, bit2 ADC valid, bit7 SAFE
 *     faults: low byte of the safety fault mask (SAFETY_FAULT_*)
 *   0x200 HEARTBEAT (master -> node, DLC 3)
 *     command(reserved, 0) counter crc
 *
 * In the safe state the IMU frame is not sent and the STATUS frame carries
 * 0xFFFF in both measurement fields, no valid bits and the SAFE bit.
 */
#ifndef INC_NODE_MESSAGES_H_
#define INC_NODE_MESSAGES_H_

#include <stdint.h>

#include "can_protocol.h"
#include "safety.h"

#define NODE_VALID_IMU            (1U << 0)
#define NODE_VALID_DIST           (1U << 1)
#define NODE_VALID_ADC            (1U << 2)
#define NODE_STATUS_SAFE          (1U << 7)
#define NODE_INVALID_U16          (0xFFFFU)

#define NODE_IMU_PAYLOAD_LEN      (6U)
#define NODE_STATUS_PAYLOAD_LEN   (6U)
#define NODE_HEARTBEAT_PAYLOAD_LEN (1U)
#define NODE_MAX_FRAMES           (2U)

typedef struct {
    int16_t  imu_x;
    int16_t  imu_y;
    int16_t  imu_z;
    uint16_t lidar_mm;
    uint16_t pot_value;
    uint8_t  valid;           /* NODE_VALID_* bits for this sample */
    uint32_t sample_cycles;   /* cycle counter when sampling started */
} SensorData_t;

typedef struct {
    uint8_t imu;
    uint8_t status;
} NodeTxCounters_t;

/*
 * Builds the frames to send for one sample into out[0..NODE_MAX_FRAMES-1]
 * and returns how many were written. Counters advance once per built frame.
 */
uint8_t NodeMsg_Build(const SensorData_t *sample, SafetyState_t state,
                      uint32_t faults, NodeTxCounters_t *ctr,
                      CanFrame_t out[NODE_MAX_FRAMES]);

#endif /* INC_NODE_MESSAGES_H_ */
