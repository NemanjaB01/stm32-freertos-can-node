/*
 * app_tasks.c
 *
 * RTOS glue for supervision, safety, CAN receive, diagnostics and fault
 * injection. The decision logic lives in the HAL-free modules (task_monitor,
 * safety, can_protocol, timing_stats); this file only wires them to
 * FreeRTOS and the peripherals.
 *
 * @implements REQ-WDG-001 REQ-WDG-002 REQ-WDG-003 REQ-WDG-004 REQ-SAF-007
 * @implements REQ-FI-001 REQ-FI-002 REQ-TIM-001 REQ-TIM-002
 */
#include <stdio.h>
#include <string.h>

#include "main.h"
#include "cmsis_os.h"

#include "app_config.h"
#include "app_handles.h"
#include "app_tasks.h"
#include "can_protocol.h"
#include "fault_injection.h"
#include "mcp2515.h"
#include "node_messages.h"
#include "task_monitor.h"
#include "timing_stats.h"

/* @implements REQ-TIM-004: stack sizes, checked by tools/stack_analysis.py,
 * which reads them from here and from the osThreadDef lines in main.c. */
#define WDG_STACK_WORDS      (192U)
#define CANRX_STACK_WORDS    (256U)
#define DIAG_STACK_WORDS     (512U)
#define CANRX_MAX_FRAMES     (4U)    /* bound the work per wake-up */

typedef enum {
    RX_STAT_OK = 0,
    RX_STAT_ID,
    RX_STAT_LENGTH,
    RX_STAT_CRC,
    RX_STAT_REPEAT,
    RX_STAT_JUMP,
    RX_STAT_COUNT
} RxStat_t;

static TaskMon_t      s_mon;
static Safety_t       s_safety;
static TimingStats_t  s_timing[APP_TIMING_COUNT];
static volatile uint32_t s_rx_stats[RX_STAT_COUNT];
static volatile uint32_t s_can_irq_cycles;

static TaskHandle_t s_wdg_task;
static TaskHandle_t s_canrx_task;
static TaskHandle_t s_diag_task;

static void WdgTask(void *arg);
static void CanRxTask(void *arg);
static void DiagTask(void *arg);

/* ------------------------------------------------------------------------ */

static void Uart_Write(const char *text)
{
    (void)HAL_UART_Transmit(&huart2, (const uint8_t *)text, (uint16_t)strlen(text), 100U);
}

static void Dwt_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0UL;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void Print_ResetCause(void)
{
    const char *cause = "other";

    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != 0U)
    {
        cause = "IWDG (task supervision)";
    }
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST) != 0U)
    {
        cause = "WWDG";
    }
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) != 0U)
    {
        cause = "software";
    }
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST) != 0U)
    {
        cause = "power-on/brown-out";
    }
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST) != 0U)
    {
        cause = "reset pin";
    }
    else
    {
        /* keep "other" */
    }
    __HAL_RCC_CLEAR_RESET_FLAGS();

    char line[64];
    (void)snprintf(line, sizeof(line), "Reset cause: %s\r\n", cause);
    Uart_Write(line);
}

void App_Init(void)
{
    const SafetyConfig_t cfg = {
        .sensor_fail_limit    = APP_SENSOR_FAIL_LIMIT,
        .can_err_limit        = APP_CAN_RX_ERR_LIMIT,
        .data_timeout_ms      = APP_DATA_TIMEOUT_MS,
        .heartbeat_timeout_ms = APP_HEARTBEAT_TIMEOUT_MS,
        .heartbeat_required   = (APP_HEARTBEAT_REQUIRED != 0U),
    };

    Print_ResetCause();
    Dwt_Init();
    /* Stop the IWDG while the core is halted by the debugger. */
    __HAL_DBGMCU_FREEZE_IWDG();

    TaskMon_Init(&s_mon);
    for (uint8_t i = 0U; i < (uint8_t)APP_TASK_COUNT; i++)
    {
        (void)TaskMon_Register(&s_mon, i);
    }

    /* Data age is measured from here; the sensor task's first cycle starts
     * shortly after the scheduler does. */
    Safety_Init(&s_safety, &cfg, HAL_GetTick());

    for (uint8_t i = 0U; i < (uint8_t)APP_TIMING_COUNT; i++)
    {
        TimingStats_Reset(&s_timing[i]);
    }

#if (APP_FAULT_INJECTION != 0U)
    Uart_Write("Fault injection enabled, send '?' for commands\r\n");
#endif
}

void App_CreateTasks(void)
{
    BaseType_t ok = pdPASS;

    ok &= xTaskCreate(WdgTask, "wdg", WDG_STACK_WORDS, NULL,
                      (UBaseType_t)(tskIDLE_PRIORITY + 5U), &s_wdg_task);
    ok &= xTaskCreate(CanRxTask, "canrx", CANRX_STACK_WORDS, NULL,
                      (UBaseType_t)(tskIDLE_PRIORITY + 4U), &s_canrx_task);
    ok &= xTaskCreate(DiagTask, "diag", DIAG_STACK_WORDS, NULL,
                      (UBaseType_t)(tskIDLE_PRIORITY + 1U), &s_diag_task);
    if (ok != pdPASS)
    {
        Error_Handler();
    }
}

/* ------------------------------------------------------------------------ */

void App_CheckIn(AppTaskId_t task)
{
    taskENTER_CRITICAL();
    TaskMon_CheckIn(&s_mon, (uint8_t)task);
    taskEXIT_CRITICAL();
}

void App_ReportSensor(SafetySensor_t sensor, bool ok)
{
    uint32_t now = HAL_GetTick();

    taskENTER_CRITICAL();
    Safety_ReportSensor(&s_safety, sensor, ok, now);
    taskEXIT_CRITICAL();
}

static void App_ReportCanRx(bool ok)
{
    uint32_t now = HAL_GetTick();

    taskENTER_CRITICAL();
    Safety_ReportCanRx(&s_safety, ok, now);
    taskEXIT_CRITICAL();
}

SafetyState_t App_SafetyEvaluate(uint32_t *faults)
{
    SafetyState_t state;
    uint32_t now = HAL_GetTick();

    taskENTER_CRITICAL();
    Safety_Evaluate(&s_safety, now);
    state = Safety_GetState(&s_safety);
    *faults = Safety_GetFaults(&s_safety);
    taskEXIT_CRITICAL();

    return state;
}

void App_RecordTiming(AppTiming_t which, uint32_t cycles)
{
    if (which < APP_TIMING_COUNT)
    {
        taskENTER_CRITICAL();
        TimingStats_Add(&s_timing[which], cycles);
        taskEXIT_CRITICAL();
    }
}

uint32_t App_Cycles(void)
{
    return DWT->CYCCNT;
}

void App_CanRxIsr(void)
{
    s_can_irq_cycles = DWT->CYCCNT;
    if (canRxSemaphoreHandle != NULL)
    {
        BaseType_t woken = pdFALSE;
        (void)xSemaphoreGiveFromISR((SemaphoreHandle_t)canRxSemaphoreHandle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/* ---- Watchdog task -------------------------------------------------------
 * Highest application priority. Closes a supervision window every
 * APP_WDG_WINDOW_MS and refreshes the IWDG only if every task checked in.
 * A stalled task therefore leads to an IWDG reset.
 */
static void WdgTask(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;)
    {
        uint32_t missing = 0UL;
        bool all_alive;
        uint32_t faults;

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_WDG_WINDOW_MS));

        taskENTER_CRITICAL();
        all_alive = TaskMon_EndWindow(&s_mon, &missing);
        taskEXIT_CRITICAL();

        if (all_alive)
        {
            (void)HAL_IWDG_Refresh(&hiwdg);
        }
        else
        {
            /* No printf here: the static stack analysis showed that
             * snprintf alone takes most of this task's stack. */
            static const char k_hex[] = "0123456789ABCDEF";
            static const char k_msg[] = "WDG: missing check-in 0x00\r\n";
            char line[sizeof(k_msg)];
            (void)memcpy(line, k_msg, sizeof(k_msg));
            line[24] = k_hex[(missing >> 4U) & 0x0FUL];
            line[25] = k_hex[missing & 0x0FUL];
            Uart_Write(line);
        }

        /* LD2: blinking = normal, steady on = safe state. */
        if (App_SafetyEvaluate(&faults) == SAFETY_STATE_SAFE)
        {
            HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
        }
        else
        {
            HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        }
    }
}

/* ---- CAN receive task ----------------------------------------------------
 * Woken by the MCP2515 INT line (or by the poll timeout, which also covers
 * a missed edge), drains the receive buffers and checks heartbeat frames.
 */
static RxStat_t RxStat_From(CanProtoResult_t r)
{
    RxStat_t s;

    switch (r)
    {
        case CANPROTO_OK:                 s = RX_STAT_OK;     break;
        case CANPROTO_ERR_ID:             s = RX_STAT_ID;     break;
        case CANPROTO_ERR_LENGTH:         s = RX_STAT_LENGTH; break;
        case CANPROTO_ERR_CRC:            s = RX_STAT_CRC;    break;
        case CANPROTO_ERR_COUNTER_REPEAT: s = RX_STAT_REPEAT; break;
        default:                          s = RX_STAT_JUMP;   break;
    }

    return s;
}

static void CanRxTask(void *arg)
{
    (void)arg;
    CanProtoRx_t hb_rx;
    CanFrame_t frame;

    CanProto_RxInit(&hb_rx, APP_CAN_ID_HEARTBEAT, NODE_HEARTBEAT_PAYLOAD_LEN,
                    APP_CAN_MAX_COUNTER_DELTA, HAL_GetTick());

    for (;;)
    {
        bool woken_by_irq = (osSemaphoreWait(canRxSemaphoreHandle, APP_CANRX_POLL_MS) == (int32_t)osOK);
        bool checked = false;

        App_CheckIn(APP_TASK_CANRX);

        for (uint8_t i = 0U; i < CANRX_MAX_FRAMES; i++)
        {
            if (MCP2515_Receive(&frame) == 0U)
            {
                break;
            }
            if (frame.id == APP_CAN_ID_HEARTBEAT)
            {
                CanProtoResult_t r;

#if (APP_FAULT_INJECTION != 0U)
                if (FaultInj_IsActive(FI_CAN_RX_CORRUPT))
                {
                    FaultInj_CorruptFrame(&frame);
                }
#endif
                r = CanProto_RxCheck(&hb_rx, &frame, HAL_GetTick());
                s_rx_stats[RxStat_From(r)]++;
                App_ReportCanRx(r == CANPROTO_OK);
                checked = true;
            }
        }

        if (woken_by_irq && checked)
        {
            App_RecordTiming(APP_TIMING_CANRX_LATENCY,
                             Timing_Elapsed(s_can_irq_cycles, DWT->CYCCNT));
        }
    }
}

/* ---- Diagnostics task ----------------------------------------------------
 * Lowest application priority: periodic timing/stack report and the UART
 * fault injection commands.
 */
static uint32_t StackFree(TaskHandle_t task)
{
    return (task != NULL) ? (uint32_t)uxTaskGetStackHighWaterMark(task) : 0UL;
}

static void Diag_Report(void)
{
    static const char *const k_timing_names[APP_TIMING_COUNT] = {
        "sensor_cycle", "comm_tx", "canrx_latency", "e2e_latency"
    };
    char line[112];
    uint32_t faults;
    SafetyState_t state = App_SafetyEvaluate(&faults);

    (void)snprintf(line, sizeof(line),
                   "\r\n--- diag t=%lu ms state=%s faults=0x%02lX fi=0x%02lX\r\n",
                   (unsigned long)HAL_GetTick(),
                   (state == SAFETY_STATE_SAFE) ? "SAFE" : "NORMAL",
                   (unsigned long)faults, (unsigned long)FaultInj_Active());
    Uart_Write(line);

    (void)snprintf(line, sizeof(line),
                   "stack free [words]: sensor=%lu comm=%lu canrx=%lu diag=%lu wdg=%lu\r\n",
                   (unsigned long)StackFree((TaskHandle_t)sensorTaskHandle),
                   (unsigned long)StackFree((TaskHandle_t)commTaskHandle),
                   (unsigned long)StackFree(s_canrx_task),
                   (unsigned long)StackFree(s_diag_task),
                   (unsigned long)StackFree(s_wdg_task));
    Uart_Write(line);

    (void)snprintf(line, sizeof(line), "heap free: now=%lu min=%lu bytes\r\n",
                   (unsigned long)xPortGetFreeHeapSize(),
                   (unsigned long)xPortGetMinimumEverFreeHeapSize());
    Uart_Write(line);

    Uart_Write("timing [us]          n      min     mean      max\r\n");
    for (uint8_t i = 0U; i < (uint8_t)APP_TIMING_COUNT; i++)
    {
        TimingStats_t t;

        taskENTER_CRITICAL();
        t = s_timing[i];
        taskEXIT_CRITICAL();

        (void)snprintf(line, sizeof(line), "%-14s %7lu %8lu %8lu %8lu\r\n",
                       k_timing_names[i], (unsigned long)t.count,
                       (unsigned long)((t.count != 0UL) ? Timing_CyclesToUs(t.min, SystemCoreClock) : 0UL),
                       (unsigned long)Timing_CyclesToUs(TimingStats_Mean(&t), SystemCoreClock),
                       (unsigned long)Timing_CyclesToUs(t.max, SystemCoreClock));
        Uart_Write(line);
    }

    (void)snprintf(line, sizeof(line),
                   "heartbeat rx: ok=%lu crc=%lu repeat=%lu jump=%lu len=%lu\r\n",
                   (unsigned long)s_rx_stats[RX_STAT_OK], (unsigned long)s_rx_stats[RX_STAT_CRC],
                   (unsigned long)s_rx_stats[RX_STAT_REPEAT], (unsigned long)s_rx_stats[RX_STAT_JUMP],
                   (unsigned long)s_rx_stats[RX_STAT_LENGTH]);
    Uart_Write(line);
}

#if (APP_FAULT_INJECTION != 0U)
static void Diag_Command(uint8_t cmd)
{
    switch (cmd)
    {
        case (uint8_t)'i': FaultInj_Toggle(FI_IMU_I2C);        break;
        case (uint8_t)'c': FaultInj_Toggle(FI_CAN_RX_CORRUPT); break;
        case (uint8_t)'t': FaultInj_Toggle(FI_CAN_TX_CORRUPT); break;
        case (uint8_t)'s': FaultInj_Set(FI_TASK_STALL);        break;
        case (uint8_t)'0': FaultInj_Clear(0xFFFFFFFFUL);       break;
        case (uint8_t)'r': Diag_Report();                      break;
        case (uint8_t)'?':
            Uart_Write("i: IMU I2C fault  c: corrupt RX heartbeat  t: corrupt TX frames\r\n"
                       "s: stall comm task (-> IWDG reset)  0: clear  r: report\r\n");
            break;
        default:
            break;
    }

    if ((cmd != (uint8_t)'r') && (cmd != (uint8_t)'?'))
    {
        char line[40];
        (void)snprintf(line, sizeof(line), "fault injection: 0x%02lX\r\n",
                       (unsigned long)FaultInj_Active());
        Uart_Write(line);
    }
}

static bool Uart_PollChar(uint8_t *ch)
{
    bool got = false;

    /* Read the data register directly: no HAL state is touched, so this
     * cannot interfere with a transmit in progress. Reading DR after SR
     * also clears an overrun. */
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE) != 0U)
    {
        *ch = (uint8_t)(huart2.Instance->DR & 0xFFUL);
        got = true;
    }
    else if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE) != 0U)
    {
        (void)huart2.Instance->DR;
    }
    else
    {
        /* nothing received */
    }

    return got;
}
#endif

static void DiagTask(void *arg)
{
    (void)arg;
    uint32_t last_report = HAL_GetTick();

    for (;;)
    {
        (void)osDelay(APP_DIAG_POLL_MS);
        App_CheckIn(APP_TASK_DIAG);

#if (APP_FAULT_INJECTION != 0U)
        uint8_t ch;
        if (Uart_PollChar(&ch))
        {
            Diag_Command(ch);
        }
#endif

        if ((uint32_t)(HAL_GetTick() - last_report) >= APP_DIAG_REPORT_MS)
        {
            last_report = HAL_GetTick();
            Diag_Report();
        }
    }
}
