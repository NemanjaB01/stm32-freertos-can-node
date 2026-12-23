#include "unity.h"
#include "task_monitor.h"

static TaskMon_t mon;

void setUp(void)
{
    TaskMon_Init(&mon);
    TEST_ASSERT_TRUE(TaskMon_Register(&mon, 0U));
    TEST_ASSERT_TRUE(TaskMon_Register(&mon, 1U));
    TEST_ASSERT_TRUE(TaskMon_Register(&mon, 2U));
}
void tearDown(void) {}

/* @verifies REQ-WDG-002 */
static void test_feed_allowed_when_all_tasks_checked_in(void)
{
    uint32_t missing = 0xFFU;
    TaskMon_CheckIn(&mon, 0U);
    TaskMon_CheckIn(&mon, 1U);
    TaskMon_CheckIn(&mon, 2U);
    TEST_ASSERT_TRUE(TaskMon_EndWindow(&mon, &missing));
    TEST_ASSERT_EQUAL_HEX32(0U, missing);
}

/* @verifies REQ-WDG-002 REQ-WDG-003 */
static void test_feed_refused_when_one_task_silent(void)
{
    uint32_t missing = 0U;
    TaskMon_CheckIn(&mon, 0U);
    TaskMon_CheckIn(&mon, 2U);
    TEST_ASSERT_FALSE(TaskMon_EndWindow(&mon, &missing));
    TEST_ASSERT_EQUAL_HEX32(1UL << 1, missing);
}

/* @verifies REQ-WDG-001 REQ-WDG-002 */
static void test_each_window_needs_fresh_check_ins(void)
{
    TaskMon_CheckIn(&mon, 0U);
    TaskMon_CheckIn(&mon, 1U);
    TaskMon_CheckIn(&mon, 2U);
    TEST_ASSERT_TRUE(TaskMon_EndWindow(&mon, NULL));
    /* nobody checked in during the second window */
    TEST_ASSERT_FALSE(TaskMon_EndWindow(&mon, NULL));
}

/* @verifies REQ-WDG-002 */
static void test_multiple_check_ins_in_one_window_count_once(void)
{
    TaskMon_CheckIn(&mon, 0U);
    TaskMon_CheckIn(&mon, 0U);
    TaskMon_CheckIn(&mon, 0U);
    TEST_ASSERT_FALSE(TaskMon_EndWindow(&mon, NULL));
}

/* @verifies REQ-WDG-002 */
static void test_unregistered_check_in_does_not_cover_registered_task(void)
{
    uint32_t missing = 0U;
    TaskMon_CheckIn(&mon, 0U);
    TaskMon_CheckIn(&mon, 1U);
    TaskMon_CheckIn(&mon, 5U);   /* not registered */
    TEST_ASSERT_FALSE(TaskMon_EndWindow(&mon, &missing));
    TEST_ASSERT_EQUAL_HEX32(1UL << 2, missing);
}

/* @verifies REQ-WDG-002 */
static void test_no_registered_tasks_never_feeds(void)
{
    TaskMon_Init(&mon);
    TEST_ASSERT_FALSE(TaskMon_EndWindow(&mon, NULL));
}

/* @verifies REQ-WDG-002 */
static void test_out_of_range_ids_rejected(void)
{
    TEST_ASSERT_FALSE(TaskMon_Register(&mon, TASKMON_MAX_TASKS));
    TaskMon_CheckIn(&mon, 200U);   /* must not crash or set anything */
    TEST_ASSERT_FALSE(TaskMon_EndWindow(&mon, NULL));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_feed_allowed_when_all_tasks_checked_in);
    RUN_TEST(test_feed_refused_when_one_task_silent);
    RUN_TEST(test_each_window_needs_fresh_check_ins);
    RUN_TEST(test_multiple_check_ins_in_one_window_count_once);
    RUN_TEST(test_unregistered_check_in_does_not_cover_registered_task);
    RUN_TEST(test_no_registered_tasks_never_feeds);
    RUN_TEST(test_out_of_range_ids_rejected);
    return UNITY_END();
}
