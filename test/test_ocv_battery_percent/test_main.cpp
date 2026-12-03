// Unit tests for ocvVoltageToPercent() in src/Power.cpp.
//
// Guards piecewise-linear interpolation over the 11-point LiPo OCV table used by
// LipoCharger::getBatteryPercent() on opt-in targets (e.g. tlora-pager) so mid/low-voltage
// readings follow the OCV curve instead of a naive 2-point straight line.
#include "Arduino.h"
#include "TestUtil.h"
#include <cstddef>
#include <cstdint>
#include <unity.h>

// Declared directly (like test_low_battery_shutdown) to avoid pulling ADC/sensor headers from Power.h.
int ocvVoltageToPercent(uint16_t packMv, const uint16_t *ocv, size_t count, uint8_t numCells);

// Matches default OCV_ARRAY in src/Power.h.
static constexpr uint16_t kDefaultOcv[11] = {4190, 4050, 3990, 3890, 3800, 3720, 3630, 3530, 3420, 3300, 3100};

void setUp(void) {}
void tearDown(void) {}

void test_ocv_above_and_at_full_is_100(void)
{
    TEST_ASSERT_EQUAL_INT(100, ocvVoltageToPercent(4190, kDefaultOcv, 11, 1));
    TEST_ASSERT_EQUAL_INT(100, ocvVoltageToPercent(4208, kDefaultOcv, 11, 1));
    TEST_ASSERT_EQUAL_INT(100, ocvVoltageToPercent(4500, kDefaultOcv, 11, 1));
}

void test_ocv_at_and_below_empty_is_0(void)
{
    TEST_ASSERT_EQUAL_INT(0, ocvVoltageToPercent(3100, kDefaultOcv, 11, 1));
    TEST_ASSERT_EQUAL_INT(0, ocvVoltageToPercent(3099, kDefaultOcv, 11, 1));
    TEST_ASSERT_EQUAL_INT(0, ocvVoltageToPercent(2500, kDefaultOcv, 11, 1));
    TEST_ASSERT_EQUAL_INT(0, ocvVoltageToPercent(0, kDefaultOcv, 11, 1));
}

void test_ocv_exact_table_knots(void)
{
    for (size_t i = 0; i < 11; i++) {
        const int expected = static_cast<int>((10 - i) * 10);
        TEST_ASSERT_EQUAL_INT(expected, ocvVoltageToPercent(kDefaultOcv[i], kDefaultOcv, 11, 1));
    }
}

void test_ocv_interpolates_between_knots(void)
{
    // Midpoint between 4190 (100%) and 4050 (90%) -> 95%
    TEST_ASSERT_EQUAL_INT(95, ocvVoltageToPercent(4120, kDefaultOcv, 11, 1));
    // Between 3630 (40%) and 3530 (30%): 3600 -> 30 + 70/100 * 10 = 37%
    TEST_ASSERT_EQUAL_INT(37, ocvVoltageToPercent(3600, kDefaultOcv, 11, 1));
    // Between 3530 (30%) and 3420 (20%): 3500 -> 20 + 80/110 * 10 = 27.27 -> 27%
    TEST_ASSERT_EQUAL_INT(27, ocvVoltageToPercent(3500, kDefaultOcv, 11, 1));
    // Midpoint between 3300 (10%) and 3100 (0%) -> 5%
    TEST_ASSERT_EQUAL_INT(5, ocvVoltageToPercent(3200, kDefaultOcv, 11, 1));
}

void test_ocv_scales_multi_cell_pack(void)
{
    // 2S pack: 2 * 3720 mV = 7440 mV -> 50%
    TEST_ASSERT_EQUAL_INT(50, ocvVoltageToPercent(7440, kDefaultOcv, 11, 2));
    // 2S pack at 2 * 4200 mV -> 100%
    TEST_ASSERT_EQUAL_INT(100, ocvVoltageToPercent(8400, kDefaultOcv, 11, 2));
    // 2S pack below 2 * 3100 mV -> 0%
    TEST_ASSERT_EQUAL_INT(0, ocvVoltageToPercent(6000, kDefaultOcv, 11, 2));
}

void test_ocv_monotonically_non_decreasing(void)
{
    int prev = 0;
    for (uint16_t mv = 3000; mv <= 4300; mv++) {
        const int pct = ocvVoltageToPercent(mv, kDefaultOcv, 11, 1);
        TEST_ASSERT_GREATER_OR_EQUAL_INT(0, pct);
        TEST_ASSERT_LESS_OR_EQUAL_INT(100, pct);
        TEST_ASSERT_GREATER_OR_EQUAL_INT(prev, pct);
        prev = pct;
    }
}

void test_ocv_rejects_invalid_inputs(void)
{
    TEST_ASSERT_EQUAL_INT(-1, ocvVoltageToPercent(3700, nullptr, 11, 1));
    TEST_ASSERT_EQUAL_INT(-1, ocvVoltageToPercent(3700, kDefaultOcv, 1, 1));
    TEST_ASSERT_EQUAL_INT(-1, ocvVoltageToPercent(3700, kDefaultOcv, 0, 1));
    TEST_ASSERT_EQUAL_INT(-1, ocvVoltageToPercent(3700, kDefaultOcv, 11, 0));

    static constexpr uint16_t kNonMonotonic[3] = {4200, 3800, 3800};
    TEST_ASSERT_EQUAL_INT(-1, ocvVoltageToPercent(3700, kNonMonotonic, 3, 1));

    static constexpr uint16_t kInverted[3] = {4200, 3600, 3800};
    TEST_ASSERT_EQUAL_INT(-1, ocvVoltageToPercent(3500, kInverted, 3, 1));
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_ocv_above_and_at_full_is_100);
    RUN_TEST(test_ocv_at_and_below_empty_is_0);
    RUN_TEST(test_ocv_exact_table_knots);
    RUN_TEST(test_ocv_interpolates_between_knots);
    RUN_TEST(test_ocv_scales_multi_cell_pack);
    RUN_TEST(test_ocv_monotonically_non_decreasing);
    RUN_TEST(test_ocv_rejects_invalid_inputs);
    exit(UNITY_END());
}

void loop() {}
