#include "unity.h"
#include "timing_stats.h"

static TimingStats_t t;

void setUp(void)
{
    TimingStats_Reset(&t);
}
void tearDown(void) {}

/* @verifies REQ-TIM-001 */
static void test_min_mean_max(void)
{
    TimingStats_Add(&t, 100U);
    TimingStats_Add(&t, 300U);
    TimingStats_Add(&t, 200U);
    TEST_ASSERT_EQUAL_UINT32(3U, t.count);
    TEST_ASSERT_EQUAL_UINT32(100U, t.min);
    TEST_ASSERT_EQUAL_UINT32(300U, t.max);
    TEST_ASSERT_EQUAL_UINT32(200U, TimingStats_Mean(&t));
    TEST_ASSERT_EQUAL_UINT32(200U, t.last);
}

/* @verifies REQ-TIM-001 */
static void test_mean_of_empty_is_zero(void)
{
    TEST_ASSERT_EQUAL_UINT32(0U, TimingStats_Mean(&t));
}

/* @verifies REQ-TIM-001 */
static void test_sum_does_not_overflow_32_bits(void)
{
    TimingStats_Add(&t, 0xF0000000UL);
    TimingStats_Add(&t, 0xF0000000UL);
    TEST_ASSERT_EQUAL_UINT32(0xF0000000UL, TimingStats_Mean(&t));
}

/* @verifies REQ-TIM-001 */
static void test_elapsed_is_wrap_safe(void)
{
    TEST_ASSERT_EQUAL_UINT32(0x20U, Timing_Elapsed(0xFFFFFFF0UL, 0x00000010UL));
}

/* @verifies REQ-TIM-001 */
static void test_cycles_to_microseconds_at_84_mhz(void)
{
    TEST_ASSERT_EQUAL_UINT32(1000U, Timing_CyclesToUs(84000U, 84000000UL));
    TEST_ASSERT_EQUAL_UINT32(0U, Timing_CyclesToUs(84000U, 0U));
}

/* @verifies REQ-TIM-001 */
static void test_count_saturates_instead_of_wrapping(void)
{
    t.count = UINT32_MAX;
    t.sum = 0U;
    TimingStats_Add(&t, 5U);
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, t.count);
    TEST_ASSERT_EQUAL_UINT32(5U, t.max);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_min_mean_max);
    RUN_TEST(test_mean_of_empty_is_zero);
    RUN_TEST(test_sum_does_not_overflow_32_bits);
    RUN_TEST(test_elapsed_is_wrap_safe);
    RUN_TEST(test_cycles_to_microseconds_at_84_mhz);
    RUN_TEST(test_count_saturates_instead_of_wrapping);
    return UNITY_END();
}
