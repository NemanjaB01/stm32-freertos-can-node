/*
 * safety.h
 *
 * Safety monitor: collects health reports (sensor reads, received CAN frames,
 * data age) and decides between NORMAL and the latched SAFE state.
 *
 * Not thread-safe by itself: on the target, calls are wrapped in a critical
 * section (see app_tasks.c).
 */
#ifndef INC_SAFETY_H_
#define INC_SAFETY_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SAFETY_STATE_NORMAL = 0,
    SAFETY_STATE_SAFE   = 1
} SafetyState_t;

typedef enum {
    SAFETY_SENSOR_IMU = 0,
    SAFETY_SENSOR_DIST,
    SAFETY_SENSOR_ADC,
    SAFETY_SENSOR_COUNT
} SafetySensor_t;

/* Fault bits. Bits 0..2 are per sensor, in SafetySensor_t order. */
#define SAFETY_FAULT_IMU            (1UL << 0)
#define SAFETY_FAULT_DIST           (1UL << 1)
#define SAFETY_FAULT_ADC            (1UL << 2)
#define SAFETY_FAULT_STALE_DATA     (1UL << 3)
#define SAFETY_FAULT_CAN_RX         (1UL << 4)
#define SAFETY_FAULT_HB_TIMEOUT     (1UL << 5)

typedef struct {
    uint8_t  sensor_fail_limit;     /* consecutive failed reads -> fault */
    uint8_t  can_err_limit;         /* consecutive rejected frames -> fault */
    uint32_t data_timeout_ms;       /* max age of last good sample */
    uint32_t heartbeat_timeout_ms;
    bool     heartbeat_required;
} SafetyConfig_t;

typedef struct {
    SafetyConfig_t cfg;
    SafetyState_t  state;
    uint32_t       faults;          /* latched, only ever gains bits */
    uint8_t        sensor_fail_cnt[SAFETY_SENSOR_COUNT];
    uint32_t       sensor_last_ok_ms[SAFETY_SENSOR_COUNT];
    uint8_t        can_err_cnt;
    uint32_t       hb_last_ok_ms;
} Safety_t;

void Safety_Init(Safety_t *s, const SafetyConfig_t *cfg, uint32_t now_ms);
void Safety_ReportSensor(Safety_t *s, SafetySensor_t sensor, bool ok, uint32_t now_ms);
void Safety_ReportCanRx(Safety_t *s, bool frame_ok, uint32_t now_ms);
/* Checks the time-based conditions; call periodically. */
void Safety_Evaluate(Safety_t *s, uint32_t now_ms);
SafetyState_t Safety_GetState(const Safety_t *s);
uint32_t Safety_GetFaults(const Safety_t *s);

#endif /* INC_SAFETY_H_ */
