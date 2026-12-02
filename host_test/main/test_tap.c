/*
 * Tap detector tests. A simulated 500 Hz accelerometer stream is fed to
 * tap_update(): gravity on Z, plus sharp spikes for taps.
 */
#include <math.h>
#include "unity.h"
#include "tap.h"
#include "airmouse_config.h"

#define MS_PER_SAMPLE (1000 / SAMPLE_HZ)
#define TAP_G 2.0f    /* tap spike, well above TAP_THRESHOLD_G */

static uint32_t s_t;
static int s_left, s_right, s_spikes;
static bool s_busy;

static void reset(void)
{
    tap_init(SAMPLE_HZ);
    s_t = 1000;  /* arbitrary non-zero start time */
    s_left = s_right = s_spikes = 0;
    s_busy = false;
}

static void feed(float ax, float ay, float az, float gyro)
{
    float a[3] = { ax, ay, az };
    tap_result_t r = tap_update(a, gyro, s_t);
    if (r.gesture == TAP_GESTURE_LEFT) s_left++;
    if (r.gesture == TAP_GESTURE_RIGHT) s_right++;
    if (r.spike) s_spikes++;
    s_busy = r.busy;
    s_t += MS_PER_SAMPLE;
}

static void still_ms(int ms)
{
    for (int i = 0; i < ms / MS_PER_SAMPLE; i++) feed(0, 0, 1.0f, 0);
}

static void tap(void)
{
    feed(TAP_G, 0, 1.0f, 0);  /* one-sample impulse */
    feed(0, 0, 1.0f, 0);
}

/* finish any pending sequence */
static void settle(void)
{
    still_ms(TAP_WINDOW_MS + 100);
}

static void test_gravity_only_no_taps(void)
{
    reset();
    still_ms(3000);
    TEST_ASSERT_EQUAL(0, s_spikes);
    TEST_ASSERT_EQUAL(0, s_left + s_right);
}

static void test_single_tap_is_ignored(void)
{
    reset();
    still_ms(200);
    tap();
    TEST_ASSERT_EQUAL(1, s_spikes);
    TEST_ASSERT_TRUE(s_busy);  /* waiting to see if more taps follow */
    settle();
    TEST_ASSERT_FALSE(s_busy);
    TEST_ASSERT_EQUAL(0, s_left + s_right);
}

static void test_double_tap_is_left_click(void)
{
    reset();
    still_ms(200);
    tap();
    still_ms(150);
    tap();
    TEST_ASSERT_EQUAL(0, s_left);  /* not until the window closes */
    settle();
    TEST_ASSERT_EQUAL(1, s_left);
    TEST_ASSERT_EQUAL(0, s_right);
}

static void test_triple_tap_is_right_click_immediately(void)
{
    reset();
    still_ms(200);
    tap();
    still_ms(150);
    tap();
    still_ms(150);
    tap();
    TEST_ASSERT_EQUAL(1, s_right);  /* fires on the 3rd tap, no wait */
    TEST_ASSERT_FALSE(s_busy);
    settle();
    TEST_ASSERT_EQUAL(1, s_right);
    TEST_ASSERT_EQUAL(0, s_left);
}

static void test_taps_too_far_apart_do_nothing(void)
{
    reset();
    still_ms(200);
    tap();
    still_ms(TAP_WINDOW_MS + 50);
    tap();
    settle();
    TEST_ASSERT_EQUAL(2, s_spikes);
    TEST_ASSERT_EQUAL(0, s_left + s_right);
}

static void test_ringing_within_refractory_counts_once(void)
{
    reset();
    still_ms(200);
    tap();
    still_ms(TAP_REFRACTORY_MS / 3);
    tap();  /* echo of the same tap */
    settle();
    TEST_ASSERT_EQUAL(1, s_spikes);
    TEST_ASSERT_EQUAL(0, s_left + s_right);
}

static void test_first_tap_right_after_init_counts(void)
{
    reset();
    feed(0, 0, 1.0f, 0);  /* prime filter */
    tap();
    TEST_ASSERT_EQUAL(1, s_spikes);
}

static void test_two_double_taps_give_two_left_clicks(void)
{
    reset();
    still_ms(200);
    tap(); still_ms(150); tap(); settle();
    tap(); still_ms(150); tap(); settle();
    TEST_ASSERT_EQUAL(2, s_left);
}

static void test_spikes_during_fast_rotation_are_ignored(void)
{
    reset();
    still_ms(200);
    float fast = TAP_MAX_GYRO_DPS + 50;
    feed(TAP_G, 0, 1.0f, fast); feed(0, 0, 1.0f, fast);
    still_ms(150);
    feed(TAP_G, 0, 1.0f, fast); feed(0, 0, 1.0f, fast);
    settle();
    TEST_ASSERT_EQUAL(0, s_spikes);
    TEST_ASSERT_EQUAL(0, s_left);
}

static void test_tilting_the_device_is_not_a_tap(void)
{
    /* rotate gravity from Z to X over 300 ms - fast wrist turn */
    reset();
    still_ms(200);
    int n = 300 / MS_PER_SAMPLE;
    for (int i = 0; i <= n; i++) {
        float th = (float)M_PI / 2 * i / n;
        feed(sinf(th), 0, cosf(th), 0);
    }
    for (int i = 0; i < 500 / MS_PER_SAMPLE; i++) feed(1.0f, 0, 0, 0);
    TEST_ASSERT_EQUAL(0, s_spikes);
}

static void test_hand_waving_is_not_a_tap(void)
{
    /* 3 Hz, ±1 g side-to-side shaking - much stronger than normal pointing */
    reset();
    still_ms(200);
    for (int i = 0; i < 2000 / MS_PER_SAMPLE; i++) {
        float t = i * MS_PER_SAMPLE / 1000.0f;
        feed(sinf(2 * (float)M_PI * 3 * t), 0, 1.0f, 0);
    }
    TEST_ASSERT_EQUAL(0, s_spikes);
}

static void test_weak_bump_below_threshold_ignored(void)
{
    reset();
    still_ms(200);
    feed(TAP_THRESHOLD_G * 0.5f, 0, 1.0f, 0);
    settle();
    TEST_ASSERT_EQUAL(0, s_spikes);
}

static void test_tap_on_any_axis(void)
{
    reset();
    still_ms(200);
    feed(0, TAP_G, 1.0f, 0); feed(0, 0, 1.0f, 0);
    still_ms(150);
    feed(0, 0, 1.0f - TAP_G, 0); feed(0, 0, 1.0f, 0);
    settle();
    TEST_ASSERT_EQUAL(1, s_left);
}

void run_tap_tests(void)
{
    RUN_TEST(test_gravity_only_no_taps);
    RUN_TEST(test_single_tap_is_ignored);
    RUN_TEST(test_double_tap_is_left_click);
    RUN_TEST(test_triple_tap_is_right_click_immediately);
    RUN_TEST(test_taps_too_far_apart_do_nothing);
    RUN_TEST(test_ringing_within_refractory_counts_once);
    RUN_TEST(test_first_tap_right_after_init_counts);
    RUN_TEST(test_two_double_taps_give_two_left_clicks);
    RUN_TEST(test_spikes_during_fast_rotation_are_ignored);
    RUN_TEST(test_tilting_the_device_is_not_a_tap);
    RUN_TEST(test_hand_waving_is_not_a_tap);
    RUN_TEST(test_weak_bump_below_threshold_ignored);
    RUN_TEST(test_tap_on_any_axis);
}
