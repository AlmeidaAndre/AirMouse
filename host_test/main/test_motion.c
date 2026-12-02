#include <math.h>
#include "unity.h"
#include "motion.h"
#include "airmouse_config.h"

static void test_shape_zero_inside_deadzone(void)
{
    TEST_ASSERT_EQUAL_FLOAT(0.0f, motion_shape(0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, motion_shape(DEADZONE_DPS * 0.99f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, motion_shape(-DEADZONE_DPS * 0.99f));
}

static void test_shape_known_value(void)
{
    float a = 10.0f;  /* 10 deg/s above the deadzone */
    float expected = SENS_PX_PER_DEG * a * (1.0f + a / ACCEL_K);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, expected, motion_shape(DEADZONE_DPS + a));
}

static void test_shape_is_odd_symmetric(void)
{
    for (float v = 0; v < 400; v += 7.3f) {
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, -motion_shape(v), motion_shape(-v));
    }
}

static void test_shape_is_monotonic_and_accelerates(void)
{
    float prev = 0, prev_gain = 0;
    for (float v = DEADZONE_DPS + 1; v < 500; v += 1) {
        float out = motion_shape(v);
        float gain = out / (v - DEADZONE_DPS);   /* px/s per deg/s */
        TEST_ASSERT_TRUE(out > prev);
        TEST_ASSERT_TRUE(gain >= prev_gain);      /* faster = more px per degree */
        prev = out;
        prev_gain = gain;
    }
}

static void test_take_int8_keeps_remainder(void)
{
    float r = 2.7f;
    TEST_ASSERT_EQUAL_INT8(2, motion_take_int8(&r));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.7f, r);

    r = -2.7f;
    TEST_ASSERT_EQUAL_INT8(-2, motion_take_int8(&r));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.7f, r);

    r = 0.4f;
    TEST_ASSERT_EQUAL_INT8(0, motion_take_int8(&r));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.4f, r);
}

static void test_take_int8_clamps_and_carries_overflow(void)
{
    float r = 300.0f;
    TEST_ASSERT_EQUAL_INT8(127, motion_take_int8(&r));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 173.0f, r);
    TEST_ASSERT_EQUAL_INT8(127, motion_take_int8(&r));
    TEST_ASSERT_EQUAL_INT8(46, motion_take_int8(&r));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, r);

    r = -200.0f;
    TEST_ASSERT_EQUAL_INT8(-127, motion_take_int8(&r));
    TEST_ASSERT_EQUAL_INT8(-73, motion_take_int8(&r));
}

static void test_slow_motion_is_not_lost(void)
{
    /* 0.3 px per tick for 1000 ticks must add up to 300 px exactly */
    float r = 0;
    int total = 0;
    for (int i = 0; i < 1000; i++) {
        r += 0.3f;
        total += motion_take_int8(&r);
    }
    TEST_ASSERT_INT_WITHIN(1, 300, total);
}

static void test_lowpass_alpha(void)
{
    float a = motion_lowpass_alpha(SMOOTH_HZ, SAMPLE_HZ);
    TEST_ASSERT_TRUE(a > 0.0f && a < 1.0f);
    /* higher cutoff -> follows input faster */
    TEST_ASSERT_TRUE(motion_lowpass_alpha(50, 500) > motion_lowpass_alpha(5, 500));
    /* matches RC formula */
    float dt = 1.0f / 500, rc = 1.0f / (2.0f * (float)M_PI * 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, dt / (rc + dt), motion_lowpass_alpha(10, 500));
}

void run_motion_tests(void)
{
    RUN_TEST(test_shape_zero_inside_deadzone);
    RUN_TEST(test_shape_known_value);
    RUN_TEST(test_shape_is_odd_symmetric);
    RUN_TEST(test_shape_is_monotonic_and_accelerates);
    RUN_TEST(test_take_int8_keeps_remainder);
    RUN_TEST(test_take_int8_clamps_and_carries_overflow);
    RUN_TEST(test_slow_motion_is_not_lost);
    RUN_TEST(test_lowpass_alpha);
}
