/*
 * timing_stats.c
 *
 * @implements REQ-TIM-001
 */
#include "timing_stats.h"

void TimingStats_Reset(TimingStats_t *t)
{
    t->count = 0UL;
    t->min = UINT32_MAX;
    t->max = 0UL;
    t->last = 0UL;
    t->sum = 0ULL;
}

void TimingStats_Add(TimingStats_t *t, uint32_t sample)
{
    if (t->count < UINT32_MAX)
    {
        t->count++;
        t->sum += (uint64_t)sample;
    }
    if (sample < t->min)
    {
        t->min = sample;
    }
    if (sample > t->max)
    {
        t->max = sample;
    }
    t->last = sample;
}

uint32_t TimingStats_Mean(const TimingStats_t *t)
{
    uint32_t mean = 0UL;

    if (t->count != 0UL)
    {
        mean = (uint32_t)(t->sum / (uint64_t)t->count);
    }

    return mean;
}

uint32_t Timing_Elapsed(uint32_t start, uint32_t end)
{
    return end - start;
}

uint32_t Timing_CyclesToUs(uint32_t cycles, uint32_t cpu_hz)
{
    uint32_t us = 0UL;

    if (cpu_hz >= 1000000UL)
    {
        us = cycles / (cpu_hz / 1000000UL);
    }

    return us;
}
