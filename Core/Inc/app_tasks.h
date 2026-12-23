/*
 * app_tasks.h
 *
 * RTOS glue for the safety features: task supervision + watchdog task,
 * CAN receive task, diagnostics task (timing/stack report, fault injection
 * commands) and thread-safe wrappers around the pure logic modules.
 */
#ifndef INC_APP_TASKS_H_
#define INC_APP_TASKS_H_

#include <stdbool.h>
#include <stdint.h>

#include "safety.h"

typedef enum {
    APP_TASK_SENSOR = 0,
    APP_TASK_COMM,
    APP_TASK_CANRX,
    APP_TASK_DIAG,
    APP_TASK_COUNT
} AppTaskId_t;

typedef enum {
    APP_TIMING_SENSOR_CYCLE = 0,  /* sensor task: start of sampling -> queued */
    APP_TIMING_COMM_TX,           /* comm task: sample received -> frames sent */
    APP_TIMING_CANRX_LATENCY,     /* MCP2515 INT edge -> heartbeat checked */
    APP_TIMING_E2E,               /* start of sampling -> last frame sent */
    APP_TIMING_COUNT
} AppTiming_t;

/* Before the scheduler starts. */
void App_Init(void);
void App_CreateTasks(void);

/* From tasks. */
void App_CheckIn(AppTaskId_t task);
void App_ReportSensor(SafetySensor_t sensor, bool ok);
SafetyState_t App_SafetyEvaluate(uint32_t *faults);
void App_RecordTiming(AppTiming_t which, uint32_t cycles);
uint32_t App_Cycles(void);

/* From the MCP2515 INT (EXTI) interrupt. */
void App_CanRxIsr(void);

#endif /* INC_APP_TASKS_H_ */
