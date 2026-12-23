#include "unity.h"
#include "crc8.h"

void setUp(void) {}
void tearDown(void) {}

/* @verifies REQ-CAN-001 */
static void test_crc8_check_value_matches_sae_j1850(void)
{
    const uint8_t data[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    TEST_ASSERT_EQUAL_HEX8(0x4B, Crc8_Compute(data, sizeof(data)));
}

/* @verifies REQ-CAN-001 */
static void test_crc8_empty_input_is_init_xor_out(void)
{
    TEST_ASSERT_EQUAL_HEX8(0x00, Crc8_Compute(NULL, 0U));
}

/* @verifies REQ-CAN-001 */
static void test_crc8_detects_every_single_bit_flip(void)
{
    uint8_t data[8] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0};
    const uint8_t good = Crc8_Compute(data, sizeof(data));

    for (unsigned byte = 0; byte < sizeof(data); byte++)
    {
        for (unsigned bit = 0; bit < 8; bit++)
        {
            data[byte] ^= (uint8_t)(1U << bit);
            TEST_ASSERT_NOT_EQUAL(good, Crc8_Compute(data, sizeof(data)));
            data[byte] ^= (uint8_t)(1U << bit);
        }
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_crc8_check_value_matches_sae_j1850);
    RUN_TEST(test_crc8_empty_input_is_init_xor_out);
    RUN_TEST(test_crc8_detects_every_single_bit_flip);
    return UNITY_END();
}
