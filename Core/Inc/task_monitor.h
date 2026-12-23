/*
 * task_monitor.h
 *
 * Task liveness supervision. Each supervised task checks in from its main
 * loop; the watchdog task closes a window periodically and may refresh the
 * hardware watchdog only if every registered task checked in during it.
 *
 * Not thread-safe by itself: on the target, calls are wrapped in a critical
 * section (see app_tasks.c).
 */
#ifndef INC_TASK_MONITOR_H_
#define INC_TASK_MONITOR_H_

#include <stdbool.h>
#include <stdint.h>

#define TASKMON_MAX_TASKS   (32U)

typedef struct {
    uint32_t registered;   /* bit n set: task n is supervised */
    uint32_t alive;        /* bit n set: task n checked in this window */
} TaskMon_t;

void TaskMon_Init(TaskMon_t *mon);

/* Returns false for an id >= TASKMON_MAX_TASKS. */
bool TaskMon_Register(TaskMon_t *mon, uint8_t id);

/* Check-ins from unregistered ids are ignored. */
void TaskMon_CheckIn(TaskMon_t *mon, uint8_t id);

/*
 * Ends the current window and starts a new one. Returns true only if at
 * least one task is registered and all registered tasks checked in.
 * missing (optional) receives the mask of tasks that did not check in.
 */
bool TaskMon_EndWindow(TaskMon_t *mon, uint32_t *missing);

#endif /* INC_TASK_MONITOR_H_ */
