/*
 * task_monitor.c
 *
 * @implements REQ-WDG-001 REQ-WDG-002
 */
#include <stddef.h>

#include "task_monitor.h"

void TaskMon_Init(TaskMon_t *mon)
{
    mon->registered = 0UL;
    mon->alive = 0UL;
}

bool TaskMon_Register(TaskMon_t *mon, uint8_t id)
{
    bool ok = false;

    if (id < TASKMON_MAX_TASKS)
    {
        mon->registered |= ((uint32_t)1U << id);
        ok = true;
    }

    return ok;
}

void TaskMon_CheckIn(TaskMon_t *mon, uint8_t id)
{
    if (id < TASKMON_MAX_TASKS)
    {
        mon->alive |= (mon->registered & ((uint32_t)1U << id));
    }
}

bool TaskMon_EndWindow(TaskMon_t *mon, uint32_t *missing)
{
    uint32_t absent = mon->registered & ~mon->alive;
    /* No registered task means nothing proves the system is alive: fail safe. */
    bool all_alive = (mon->registered != 0UL) && (absent == 0UL);

    if (missing != NULL)
    {
        *missing = absent;
    }
    mon->alive = 0UL;

    return all_alive;
}
