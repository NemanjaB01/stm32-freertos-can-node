#include "unity.h"
#include "can_protocol.h"

#define ID      0x200U
#define PAYLOAD 1U

static CanProtoRx_t rx;

void setUp(void)
{
    CanProto_RxInit(&rx, ID, PAYLOAD, 2U, 0U);
}
void tearDown(void) {}

static CanFrame_t make(uint8_t counter)
{
    const uint8_t payload[PAYLOAD] = {0x00};
    CanFrame_t f;
    TEST_ASSERT_TRUE(CanProto_Pack(ID, payload, PAYLOAD, counter, &f));
    return f;
}

/* @verifies REQ-CAN-001 REQ-CAN-002 */
static void test_pack_appends_counter_and_crc(void)
{
    const uint8_t payload[3] = {0xAA, 0xBB, 0xCC};
    CanFrame_t f;

    TEST_ASSERT_TRUE(CanProto_Pack(0x101U, payload, 3U, 7U, &f));
    TEST_ASSERT_EQUAL_UINT32(0x101U, f.id);
    TEST_ASSERT_EQUAL_UINT8(5U, f.dlc);
    TEST_ASSERT_EQUAL_HEX8(0xAA, f.data[0]);
    TEST_ASSERT_EQUAL_HEX8(0xCC, f.data[2]);
    TEST_ASSERT_EQUAL_UINT8(7U, f.data[3]);
    TEST_ASSERT_EQUAL_HEX8(CanProto_Crc(0x101U, f.data, 4U), f.data[4]);
}

/* @verifies REQ-CAN-001 */
static void test_pack_rejects_payload_longer_than_six_bytes(void)
{
    const uint8_t payload[7] = {0};
    CanFrame_t f;
    TEST_ASSERT_FALSE(CanProto_Pack(ID, payload, 7U, 0U, &f));
}

/* @verifies REQ-CAN-001 */
static void test_crc_covers_can_id(void)
{
    const uint8_t data[2] = {0x00, 0x01};
    TEST_ASSERT_NOT_EQUAL(CanProto_Crc(0x100U, data, 2U), CanProto_Crc(0x101U, data, 2U));
}

/* @verifies REQ-CAN-002 REQ-CAN-004 */
static void test_consecutive_counters_accepted_including_wrap(void)
{
    for (unsigned i = 250U; i < 260U; i++)
    {
        CanFrame_t f = make((uint8_t)i);
        TEST_ASSERT_EQUAL(CANPROTO_OK, CanProto_RxCheck(&rx, &f, i));
    }
}

/* @verifies REQ-CAN-003 */
static void test_corrupted_payload_rejected_as_crc_error(void)
{
    CanFrame_t f = make(0U);
    f.data[0] ^= 0x01U;
    TEST_ASSERT_EQUAL(CANPROTO_ERR_CRC, CanProto_RxCheck(&rx, &f, 0U));
}

/* @verifies REQ-CAN-003 */
static void test_corrupted_counter_rejected_as_crc_error(void)
{
    CanFrame_t f = make(0U);
    f.data[1] ^= 0x80U;
    TEST_ASSERT_EQUAL(CANPROTO_ERR_CRC, CanProto_RxCheck(&rx, &f, 0U));
}

/* @verifies REQ-CAN-003 */
static void test_wrong_length_rejected(void)
{
    CanFrame_t f = make(0U);
    f.dlc = 4U;
    TEST_ASSERT_EQUAL(CANPROTO_ERR_LENGTH, CanProto_RxCheck(&rx, &f, 0U));
}

/* @verifies REQ-CAN-003 */
static void test_wrong_id_rejected(void)
{
    CanFrame_t f = make(0U);
    f.id = 0x201U;
    TEST_ASSERT_EQUAL(CANPROTO_ERR_ID, CanProto_RxCheck(&rx, &f, 0U));
}

/* @verifies REQ-CAN-003 */
static void test_frame_with_correct_crc_for_other_id_rejected(void)
{
    /* Masquerade: a valid frame of ID 0x201 delivered as 0x200. */
    const uint8_t payload[PAYLOAD] = {0x00};
    CanFrame_t f;
    TEST_ASSERT_TRUE(CanProto_Pack(0x201U, payload, PAYLOAD, 0U, &f));
    f.id = ID;
    TEST_ASSERT_EQUAL(CANPROTO_ERR_CRC, CanProto_RxCheck(&rx, &f, 0U));
}

/* @verifies REQ-CAN-004 */
static void test_repeated_counter_rejected(void)
{
    CanFrame_t f = make(5U);
    TEST_ASSERT_EQUAL(CANPROTO_OK, CanProto_RxCheck(&rx, &f, 0U));
    TEST_ASSERT_EQUAL(CANPROTO_ERR_COUNTER_REPEAT, CanProto_RxCheck(&rx, &f, 10U));
}

/* @verifies REQ-CAN-004 */
static void test_one_lost_frame_tolerated_with_max_delta_two(void)
{
    CanFrame_t a = make(5U);
    CanFrame_t b = make(7U);
    TEST_ASSERT_EQUAL(CANPROTO_OK, CanProto_RxCheck(&rx, &a, 0U));
    TEST_ASSERT_EQUAL(CANPROTO_OK, CanProto_RxCheck(&rx, &b, 10U));
}

/* @verifies REQ-CAN-004 */
static void test_counter_jump_rejected_then_resynchronised(void)
{
    CanFrame_t a = make(5U);
    CanFrame_t b = make(9U);
    CanFrame_t c = make(10U);
    TEST_ASSERT_EQUAL(CANPROTO_OK, CanProto_RxCheck(&rx, &a, 0U));
    TEST_ASSERT_EQUAL(CANPROTO_ERR_COUNTER_JUMP, CanProto_RxCheck(&rx, &b, 10U));
    TEST_ASSERT_EQUAL(CANPROTO_OK, CanProto_RxCheck(&rx, &c, 20U));
}

/* @verifies REQ-CAN-005 */
static void test_stale_after_timeout_without_valid_frame(void)
{
    CanFrame_t f = make(0U);
    TEST_ASSERT_FALSE(CanProto_RxIsStale(&rx, 500U, 500U));
    TEST_ASSERT_TRUE(CanProto_RxIsStale(&rx, 501U, 500U));

    TEST_ASSERT_EQUAL(CANPROTO_OK, CanProto_RxCheck(&rx, &f, 600U));
    TEST_ASSERT_FALSE(CanProto_RxIsStale(&rx, 1100U, 500U));
    TEST_ASSERT_TRUE(CanProto_RxIsStale(&rx, 1101U, 500U));
}

/* @verifies REQ-CAN-005 */
static void test_rejected_frames_do_not_refresh_age(void)
{
    CanFrame_t f = make(0U);
    f.data[0] ^= 0x01U;
    (void)CanProto_RxCheck(&rx, &f, 400U);
    TEST_ASSERT_TRUE(CanProto_RxIsStale(&rx, 501U, 500U));
}

/* @verifies REQ-CAN-005 */
static void test_staleness_survives_tick_wraparound(void)
{
    CanProto_RxInit(&rx, ID, PAYLOAD, 2U, 0xFFFFFF00UL);
    TEST_ASSERT_FALSE(CanProto_RxIsStale(&rx, 0x00000010UL, 500U));
    TEST_ASSERT_TRUE(CanProto_RxIsStale(&rx, 0x00000200UL, 500U));
}

/* @verifies REQ-CAN-001 */
static void test_pack_rejects_null_frame(void)
{
    const uint8_t payload[1] = {0};
    TEST_ASSERT_FALSE(CanProto_Pack(ID, payload, 1U, 0U, NULL));
}

/* @verifies REQ-CAN-001 */
static void test_crc_length_clamped_to_seven_bytes(void)
{
    const uint8_t data[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    TEST_ASSERT_EQUAL_HEX8(CanProto_Crc(ID, data, 7U), CanProto_Crc(ID, data, 8U));
}

/* @verifies REQ-CAN-003 */
static void test_impossible_lengths_rejected_even_if_configured(void)
{
    CanFrame_t f = make(0U);

    CanProto_RxInit(&rx, ID, 7U, 2U, 0U);      /* would expect DLC 9 */
    f.dlc = 9U;
    TEST_ASSERT_EQUAL(CANPROTO_ERR_LENGTH, CanProto_RxCheck(&rx, &f, 0U));

    CanProto_RxInit(&rx, ID, 255U, 2U, 0U);    /* wraps to DLC 1 */
    f.dlc = 1U;
    TEST_ASSERT_EQUAL(CANPROTO_ERR_LENGTH, CanProto_RxCheck(&rx, &f, 0U));
}

/* @verifies REQ-CAN-004 */
static void test_max_delta_zero_treated_as_one(void)
{
    CanFrame_t a = make(1U);
    CanFrame_t b = make(3U);
    CanProto_RxInit(&rx, ID, PAYLOAD, 0U, 0U);
    TEST_ASSERT_EQUAL(CANPROTO_OK, CanProto_RxCheck(&rx, &a, 0U));
    TEST_ASSERT_EQUAL(CANPROTO_ERR_COUNTER_JUMP, CanProto_RxCheck(&rx, &b, 0U));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_pack_appends_counter_and_crc);
    RUN_TEST(test_pack_rejects_payload_longer_than_six_bytes);
    RUN_TEST(test_crc_covers_can_id);
    RUN_TEST(test_consecutive_counters_accepted_including_wrap);
    RUN_TEST(test_corrupted_payload_rejected_as_crc_error);
    RUN_TEST(test_corrupted_counter_rejected_as_crc_error);
    RUN_TEST(test_wrong_length_rejected);
    RUN_TEST(test_wrong_id_rejected);
    RUN_TEST(test_frame_with_correct_crc_for_other_id_rejected);
    RUN_TEST(test_repeated_counter_rejected);
    RUN_TEST(test_one_lost_frame_tolerated_with_max_delta_two);
    RUN_TEST(test_counter_jump_rejected_then_resynchronised);
    RUN_TEST(test_stale_after_timeout_without_valid_frame);
    RUN_TEST(test_rejected_frames_do_not_refresh_age);
    RUN_TEST(test_staleness_survives_tick_wraparound);
    RUN_TEST(test_pack_rejects_null_frame);
    RUN_TEST(test_crc_length_clamped_to_seven_bytes);
    RUN_TEST(test_impossible_lengths_rejected_even_if_configured);
    RUN_TEST(test_max_delta_zero_treated_as_one);
    return UNITY_END();
}
