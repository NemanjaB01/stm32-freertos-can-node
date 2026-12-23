/*
 * app_config.h
 *
 * Central tuning constants for the safety, monitoring and diagnostics features.
 * Every value here is referenced from docs/design.md.
 */
#ifndef INC_APP_CONFIG_H_
#define INC_APP_CONFIG_H_

/* ---- Task supervision / watchdog (DES-WDG) ----------------------------- */
/* Every supervised task must check in at least once per window.          */
#define APP_WDG_WINDOW_MS            (500U)
/* IWDG (set in DataLogger.ioc / MX_IWDG_Init): LSI ~32 kHz (17..47 kHz),  */
/* prescaler 64, reload 1000 -> ~2.0 s nominal, 1.36 s with the fastest LSI */
/* (still > 2 windows), 3.76 s with the slowest.                            */

/* ---- Task timing --------------------------------------------------------*/
#define APP_SENSOR_PERIOD_MS         (100U)
#define APP_COMM_QUEUE_TIMEOUT_MS    (200U)
#define APP_CANRX_POLL_MS            (100U)
#define APP_DIAG_POLL_MS             (50U)
#define APP_DIAG_REPORT_MS           (5000U)

/* ---- Safety monitor thresholds (DES-SAF) -------------------------------- */
#define APP_SENSOR_FAIL_LIMIT        (3U)    /* consecutive failed reads    */
#define APP_DATA_TIMEOUT_MS          (500U)  /* max age of a good sample    */
#define APP_CAN_RX_ERR_LIMIT         (3U)    /* consecutive bad CAN frames  */
#define APP_HEARTBEAT_TIMEOUT_MS     (500U)
/* Set to 1 when a bus master sends the 0x200 heartbeat. With 0, received   */
/* heartbeats are still checked (CRC/counter), only their absence is not a  */
/* fault, so the node keeps working on a bench with a passive receiver.     */
#define APP_HEARTBEAT_REQUIRED       (0U)

/* ---- CAN application protocol (DES-CAN) --------------------------------- */
#define APP_CAN_ID_IMU               (0x100UL)
#define APP_CAN_ID_STATUS            (0x101UL)
#define APP_CAN_ID_HEARTBEAT         (0x200UL)
#define APP_CAN_MAX_COUNTER_DELTA    (2U)    /* tolerate one lost frame     */

/* ---- Fault injection (DES-FI) ------------------------------------------- */
/* @implements REQ-FI-002 */
/* Enabled in the Debug configuration only (CubeIDE defines DEBUG there).  */
#if defined(DEBUG)
#define APP_FAULT_INJECTION          (1U)
#else
#define APP_FAULT_INJECTION          (0U)
#endif

#endif /* INC_APP_CONFIG_H_ */
