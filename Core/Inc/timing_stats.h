/*
 * timing_stats.h
 *
 * Min / mean / max accumulator for execution and response time samples,
 * in CPU cycles (DWT->CYCCNT on the target).
 */
#ifndef INC_TIMING_STATS_H_
#define INC_TIMING_STATS_H_

#include <stdint.h>

typedef struct {
    uint32_t count;
    uint32_t min;
    uint32_t max;
    uint32_t last;
    uint64_t sum;
} TimingStats_t;

void TimingStats_Reset(TimingStats_t *t);
void TimingStats_Add(TimingStats_t *t, uint32_t sample);
uint32_t TimingStats_Mean(const TimingStats_t *t);

/* Wrap-safe difference of two free-running 32-bit cycle counter readings. */
uint32_t Timing_Elapsed(uint32_t start, uint32_t end);

uint32_t Timing_CyclesToUs(uint32_t cycles, uint32_t cpu_hz);

#endif /* INC_TIMING_STATS_H_ */
