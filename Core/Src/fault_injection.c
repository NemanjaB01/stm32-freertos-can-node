/*
 * fault_injection.c
 *
 * @implements REQ-FI-001
 */
#include <stddef.h>

#include "fault_injection.h"

static volatile uint32_t s_active = 0UL;

void FaultInj_Set(uint32_t faults)
{
    s_active = s_active | faults;
}

void FaultInj_Clear(uint32_t faults)
{
    s_active = s_active & ~faults;
}

void FaultInj_Toggle(uint32_t faults)
{
    s_active = s_active ^ faults;
}

uint32_t FaultInj_Active(void)
{
    return s_active;
}

bool FaultInj_IsActive(uint32_t fault)
{
    return (s_active & fault) != 0UL;
}

void FaultInj_CorruptFrame(CanFrame_t *frame)
{
    if ((frame != NULL) && (frame->dlc > 0U))
    {
        frame->data[0] ^= 0x01U;
    }
}
