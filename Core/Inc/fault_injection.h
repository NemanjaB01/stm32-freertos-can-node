/*
 * fault_injection.h
 *
 * Software fault injection hooks, used to show that each detection
 * mechanism actually leads to the safe state (or to a watchdog reset).
 * Only the diagnostics task sets faults; other tasks only read them.
 */
#ifndef INC_FAULT_INJECTION_H_
#define INC_FAULT_INJECTION_H_

#include <stdbool.h>
#include <stdint.h>

#include "can_protocol.h"

#define FI_IMU_I2C          (1UL << 0)   /* IMU reads fail as if the bus broke */
#define FI_CAN_RX_CORRUPT   (1UL << 1)   /* flip a bit in received frames     */
#define FI_CAN_TX_CORRUPT   (1UL << 2)   /* flip a bit in transmitted frames  */
#define FI_TASK_STALL       (1UL << 3)   /* comm task stops checking in       */

void FaultInj_Set(uint32_t faults);
void FaultInj_Clear(uint32_t faults);
void FaultInj_Toggle(uint32_t faults);
uint32_t FaultInj_Active(void);
bool FaultInj_IsActive(uint32_t fault);

/* Flips the least significant bit of the first data byte. */
void FaultInj_CorruptFrame(CanFrame_t *frame);

#endif /* INC_FAULT_INJECTION_H_ */
