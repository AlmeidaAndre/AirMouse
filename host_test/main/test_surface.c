/*
 * Table-mode tests. A simulated 500 Hz IMU stream (accel in g, gyro in deg/s)
 * is fed to surface_update(). The sensor's up axis is YAW_AXIS (Z), and the
 * pointer head is on -Y: forward = -Y, right = -X (see airmouse_config.h).
 */
#include <math.h>
#include <stdint.h>
#include "unity.h"
#include "surface.h"
#include "airmouse_config.h"

#define G 9.80665f

static surface_t s;
static float s_px[2];
static uint32_t s_rng = 12345;

/* small deterministic noise, roughly like the MPU-6050 after filtering */
static float noise(float amp)
{
    s_rng = s_rng * 1664525u + 1013904223u;
    return amp * (((s_rng >> 8) & 0xFFFF) / 32768.0f - 1.0f);
}

static void reset_with(bool air_enabled)
{
    surface_init(&s, SAMPLE_HZ, air_enabled);
    s_px[0] = s_px[1] = 0;
    s_rng = 12345;
}

/* most tests: air mode on (strictest table entry) */
static void reset(void)
{
    surface_init(&s, SAMPLE_HZ, true);
    s_px[0] = s_px[1] = 0;
    s_rng = 12345;
}

/* one sample; accel = gravity + extra, in g */
static input_mode_t feed(const float grav[3], const float extra[3], const float gyro[3], float acc_noise)
{
    float a[3], px[2];
    for (int k = 0; k < 3; k++) a[k] = grav[k] + extra[k] + noise(acc_noise);
    input_mode_t m = surface_update(&s, a, gyro, px);
    s_px[0] += px[0];
    s_px[1] += px[1];
    return m;
}

static const float FLAT[3] = { 0, 0, 1.0f };
static const float ZERO[3] = { 0, 0, 0 };

static input_mode_t rest_ms(const float grav[3], int ms, float acc_noise)
{
    input_mode_t m = INPUT_MODE_AIR;
    for (int i = 0; i < ms * SAMPLE_HZ / 1000; i++) m = feed(grav, ZERO, ZERO, acc_noise);
    return m;
}

/* Slide `mm` along screen direction (dir_x, dir_y) in `ms` milliseconds with a
 * smooth accelerate/decelerate profile: a(t) = A sin(2 pi t / T).
 * decel_gain > 1 makes the stopping phase stronger (integration error). */
static void slide(float dir_x, float dir_y, float mm, int ms, float decel_gain)
{
    float T = ms / 1000.0f;
    float A = 2.0f * (float)M_PI * (mm / 1000.0f) / (T * T);  /* m/s^2 */
    int n = ms * SAMPLE_HZ / 1000;
    for (int i = 0; i < n; i++) {
        float t = (float)i / SAMPLE_HZ;
        float acc = A * sinf(2.0f * (float)M_PI * t / T);
        if (acc < 0) acc *= decel_gain;
        float sx = dir_x * acc / G, sy = dir_y * acc / G;
        /* screen -> sensor: screen x = X_SIGN * sensor X, screen y = Y_SIGN * sensor Y */
        float extra[3] = { 0, 0, 0 };
        extra[TABLE_X_AXIS] = sx / TABLE_X_SIGN;
        extra[TABLE_Y_AXIS] = sy / TABLE_Y_SIGN;
        feed(FLAT, extra, ZERO, 0.003f);
    }
}

static void enter_table(void)
{
    reset();
    TEST_ASSERT_EQUAL(INPUT_MODE_TABLE, rest_ms(FLAT, TABLE_ENTER_MS + 100, 0.003f));
    s_px[0] = s_px[1] = 0;
}

/* ---------------- mode switching ---------------- */

static void test_starts_in_air_mode(void)
{
    reset();
    float px[2];
    TEST_ASSERT_EQUAL(INPUT_MODE_AIR, surface_update(&s, FLAT, ZERO, px));
}

static void test_resting_flat_enters_table_mode(void)
{
    reset();
    TEST_ASSERT_EQUAL(INPUT_MODE_AIR, rest_ms(FLAT, TABLE_ENTER_MS - 100, 0.003f));
    TEST_ASSERT_EQUAL(INPUT_MODE_TABLE, rest_ms(FLAT, 200, 0.003f));
}

static void test_hand_tremor_stays_in_air_mode(void)
{
    /* held flat, but a hand always wobbles a few deg/s */
    reset();
    input_mode_t m = INPUT_MODE_AIR;
    for (int i = 0; i < 3 * SAMPLE_HZ; i++) {
        float t = (float)i / SAMPLE_HZ;
        float gyro[3] = { 2.0f * sinf(2 * (float)M_PI * 8 * t), 1.5f * sinf(2 * (float)M_PI * 6 * t), 1.0f };
        m = feed(FLAT, ZERO, gyro, 0.003f);
        TEST_ASSERT_EQUAL(INPUT_MODE_AIR, m);
    }
}

static void test_still_but_tilted_stays_in_air_mode(void)
{
    reset();
    float tilted[3] = { 0, sinf(0.6f), cosf(0.6f) };  /* ~34 deg */
    TEST_ASSERT_EQUAL(INPUT_MODE_AIR, rest_ms(tilted, 2000, 0.003f));
}

static void test_lifting_returns_to_air_mode(void)
{
    /* picking it up: tilting at 60 deg/s passes TABLE_EXIT_TILT_DEG fast */
    enter_table();
    float pitch[3] = { 60.0f, 0, 0 };
    input_mode_t m = INPUT_MODE_TABLE;
    for (int i = 0; i < SAMPLE_HZ / 4 && m == INPUT_MODE_TABLE; i++) m = feed(FLAT, ZERO, pitch, 0);
    TEST_ASSERT_EQUAL(INPUT_MODE_AIR, m);
}

static void test_sliding_wobble_stays_in_table_mode(void)
{
    /* measured on the real board: slides cause short 12-35 deg/s wobbles */
    enter_table();
    for (int burst = 0; burst < 10; burst++) {
        for (int i = 0; i < 15; i++) {  /* 30 ms wobble, back and forth */
            float w = 35.0f * sinf(2 * (float)M_PI * i / 15.0f);
            float gyro[3] = { w * 0.4f, w, 0 };
            TEST_ASSERT_EQUAL(INPUT_MODE_TABLE, feed(FLAT, ZERO, gyro, 0.003f));
        }
        rest_ms(FLAT, 100, 0.003f);
    }
}

static void test_one_sided_shove_wobble_stays_in_table_mode(void)
{
    /* a single 35 deg/s jolt lasting 20 ms = 0.7 deg of tilt */
    enter_table();
    float gyro[3] = { 0, 35.0f, 0 };
    for (int i = 0; i < 10; i++) TEST_ASSERT_EQUAL(INPUT_MODE_TABLE, feed(FLAT, ZERO, gyro, 0.003f));
    TEST_ASSERT_EQUAL(INPUT_MODE_TABLE, rest_ms(FLAT, 300, 0.003f));
}

static void test_gyro_bias_does_not_cause_exit(void)
{
    /* 1 deg/s of residual gyro bias for 10 s must not add up to a "lift" */
    enter_table();
    float gyro[3] = { 1.0f, -1.0f, 0 };
    for (int i = 0; i < 10 * SAMPLE_HZ; i++) {
        TEST_ASSERT_EQUAL(INPUT_MODE_TABLE, feed(FLAT, ZERO, gyro, 0.003f));
    }
}

static void test_slow_twist_on_table_stays_in_table_mode(void)
{
    enter_table();
    float yaw[3] = { 0, 0, 30.0f };
    for (int i = 0; i < SAMPLE_HZ / 2; i++) {
        TEST_ASSERT_EQUAL(INPUT_MODE_TABLE, feed(FLAT, ZERO, yaw, 0.003f));
    }
}

static void test_air_mode_produces_no_table_motion(void)
{
    reset();
    float extra[3] = { 0.3f, 0.3f, 0 };
    for (int i = 0; i < 200; i++) feed(FLAT, extra, ZERO, 0);
    TEST_ASSERT_EQUAL_FLOAT(0, s_px[0]);
    TEST_ASSERT_EQUAL_FLOAT(0, s_px[1]);
}

/* ---------------- table motion ---------------- */

static void test_resting_on_table_does_not_drift(void)
{
    enter_table();
    rest_ms(FLAT, 3000, 0.004f);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 0, s_px[0]);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 0, s_px[1]);
}

static void test_tilted_table_does_not_drift(void)
{
    /* 4 deg tilted table: gravity leaks 0.07 g into X - must be calibrated out */
    reset();
    float tilted[3] = { sinf(0.07f), 0, cosf(0.07f) };
    TEST_ASSERT_EQUAL(INPUT_MODE_TABLE, rest_ms(tilted, TABLE_ENTER_MS + 100, 0.003f));
    s_px[0] = s_px[1] = 0;
    rest_ms(tilted, 3000, 0.004f);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 0, s_px[0]);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 0, s_px[1]);
}

static void test_slide_right_moves_cursor_right(void)
{
    enter_table();
    slide(1, 0, 50, 300, 1.0f);
    rest_ms(FLAT, 300, 0.003f);
    float expected = 50 * TABLE_PX_PER_MM;
    TEST_ASSERT_FLOAT_WITHIN(expected * 0.25f, expected, s_px[0]);
    TEST_ASSERT_FLOAT_WITHIN(expected * 0.05f, 0, s_px[1]);
}

static void test_slide_forward_moves_cursor_up(void)
{
    enter_table();
    slide(0, -1, 40, 250, 1.0f);  /* screen up = negative dy */
    rest_ms(FLAT, 300, 0.003f);
    float expected = -40 * TABLE_PX_PER_MM;
    TEST_ASSERT_FLOAT_WITHIN(-expected * 0.25f, expected, s_px[1]);
    TEST_ASSERT_FLOAT_WITHIN(-expected * 0.05f, 0, s_px[0]);
}

static void test_diagonal_slide(void)
{
    enter_table();
    slide(0.7071f, 0.7071f, 50, 300, 1.0f);
    rest_ms(FLAT, 300, 0.003f);
    float expected = 50 * 0.7071f * TABLE_PX_PER_MM;
    TEST_ASSERT_FLOAT_WITHIN(expected * 0.3f, expected, s_px[0]);
    TEST_ASSERT_FLOAT_WITHIN(expected * 0.3f, expected, s_px[1]);
}

static void test_no_drift_after_slide_stops(void)
{
    enter_table();
    slide(1, 0, 50, 300, 1.0f);
    rest_ms(FLAT, 200, 0.003f);
    float after = s_px[0];
    rest_ms(FLAT, 2000, 0.004f);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, after, s_px[0]);
}

static void test_hard_stop_does_not_bounce_back(void)
{
    /* stopping 20% harder than starting leaves negative velocity behind:
     * the cursor must not run backwards */
    enter_table();
    slide(1, 0, 50, 300, 1.2f);
    float peak_px = s_px[0];
    rest_ms(FLAT, 500, 0.003f);
    float expected = 50 * TABLE_PX_PER_MM;
    TEST_ASSERT_TRUE(s_px[0] > expected * 0.75f);
    TEST_ASSERT_FLOAT_WITHIN(expected * 0.05f, peak_px, s_px[0]);
}

static void test_back_and_forth_returns_near_start(void)
{
    enter_table();
    slide(1, 0, 40, 250, 1.0f);
    rest_ms(FLAT, 150, 0.003f);
    float right = s_px[0];
    slide(-1, 0, 40, 250, 1.0f);
    rest_ms(FLAT, 300, 0.003f);
    TEST_ASSERT_TRUE(right > 40 * TABLE_PX_PER_MM * 0.75f);
    TEST_ASSERT_FLOAT_WITHIN(right * 0.25f, 0, s_px[0]);
}

static void test_reset_motion_stops_movement(void)
{
    enter_table();
    slide(1, 0, 25, 150, 0.0f);  /* accelerate only: leaves the device "moving" */
    surface_reset_motion(&s);
    float at_reset = s_px[0];
    rest_ms(FLAT, 500, 0.003f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, at_reset, s_px[0]);
}

static void test_missing_deceleration_does_not_run_away(void)
{
    /* measured on the real board: speed got stuck at 0.36 m/s because the
     * stop was under-measured and a resting hand kept the gyro at ~10 deg/s.
     * Accelerate only, then hold still with hand tremor: must stop quickly. */
    enter_table();
    slide(1, 0, 25, 150, 0.0f);
    float at_stop = s_px[0];
    for (int i = 0; i < SAMPLE_HZ; i++) {  /* 1 s, hand resting on it */
        float t = (float)i / SAMPLE_HZ;
        float gyro[3] = { 8.0f * sinf(2 * (float)M_PI * 7 * t), 10.0f * sinf(2 * (float)M_PI * 9 * t), 5.0f };
        feed(FLAT, ZERO, gyro, 0.004f);
    }
    float coasted_mm = (s_px[0] - at_stop) / TABLE_PX_PER_MM;
    TEST_ASSERT_TRUE_MESSAGE(coasted_mm < 40.0f, "coasted too far after the hand stopped");
    float before = s_px[0];
    rest_ms(FLAT, 1000, 0.004f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, before, s_px[0]);
}

static void test_hand_resting_on_it_does_not_drift(void)
{
    enter_table();
    for (int i = 0; i < 3 * SAMPLE_HZ; i++) {
        float t = (float)i / SAMPLE_HZ;
        float gyro[3] = { 6.0f * sinf(2 * (float)M_PI * 7 * t), 9.0f * sinf(2 * (float)M_PI * 9 * t), 4.0f };
        feed(FLAT, ZERO, gyro, 0.005f);
    }
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 0, s_px[0]);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 0, s_px[1]);
}

static void test_settling_at_new_angle_after_slide_does_not_drift(void)
{
    /* measured on the real board: after a slide it rested ~0.01-0.02 g
     * different on X (slightly different angle) and the cursor crept */
    enter_table();
    slide(1, 0, 40, 250, 1.0f);
    float settled[3] = { 0.015f, -0.01f, 0.9998f };
    rest_ms(settled, 300, 0.003f);
    float after = s_px[0], after_y = s_px[1];
    rest_ms(settled, 3000, 0.003f);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, after, s_px[0]);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, after_y, s_px[1]);
}

/* ---------------- table-only (air mode off) ---------------- */

static input_mode_t rest_with_hand_ms(int ms)
{
    input_mode_t m = INPUT_MODE_AIR;
    for (int i = 0; i < ms * SAMPLE_HZ / 1000; i++) {
        float t = (float)i / SAMPLE_HZ;
        float gyro[3] = { 6.0f * sinf(2 * (float)M_PI * 7 * t), 9.0f * sinf(2 * (float)M_PI * 9 * t), 4.0f };
        m = feed(FLAT, ZERO, gyro, 0.004f);
    }
    return m;
}

static void lift(void)
{
    float pitch[3] = { 60.0f, 0, 0 };
    for (int i = 0; i < SAMPLE_HZ / 4; i++) feed(FLAT, ZERO, pitch, 0);
}

static void test_table_only_enters_quickly_with_hand_on_it(void)
{
    reset_with(false);
    TEST_ASSERT_EQUAL(INPUT_MODE_TABLE, rest_with_hand_ms(TABLE_RESUME_MS + 100));
}

static void test_table_only_lift_reports_lifted_then_resumes(void)
{
    reset_with(false);
    rest_ms(FLAT, 300, 0.003f);
    lift();
    TEST_ASSERT_EQUAL(INPUT_MODE_AIR, s.mode);
    TEST_ASSERT_EQUAL(INPUT_MODE_TABLE, rest_with_hand_ms(TABLE_RESUME_MS + 150));
}

static void test_table_only_slides_after_resume(void)
{
    reset_with(false);
    rest_ms(FLAT, 300, 0.003f);
    lift();
    rest_with_hand_ms(TABLE_RESUME_MS + 150);
    s_px[0] = s_px[1] = 0;
    slide(1, 0, 40, 250, 1.0f);
    rest_ms(FLAT, 300, 0.003f);
    float expected = 40 * TABLE_PX_PER_MM;
    TEST_ASSERT_FLOAT_WITHIN(expected * 0.25f, expected, s_px[0]);
}

static void test_table_only_does_not_resume_while_moving(void)
{
    reset_with(false);
    rest_ms(FLAT, 300, 0.003f);
    lift();
    /* waved around in the air: not steady -> stays lifted */
    for (int i = 0; i < SAMPLE_HZ; i++) {
        float t = (float)i / SAMPLE_HZ;
        float extra[3] = { 0.3f * sinf(2 * (float)M_PI * 2 * t), 0.2f * cosf(2 * (float)M_PI * 3 * t), 0 };
        float gyro[3] = { 30.0f * sinf(2 * (float)M_PI * 2 * t), 0, 10.0f };
        TEST_ASSERT_EQUAL(INPUT_MODE_AIR, feed(FLAT, extra, gyro, 0.004f));
    }
}

void run_surface_tests(void)
{
    RUN_TEST(test_starts_in_air_mode);
    RUN_TEST(test_resting_flat_enters_table_mode);
    RUN_TEST(test_hand_tremor_stays_in_air_mode);
    RUN_TEST(test_still_but_tilted_stays_in_air_mode);
    RUN_TEST(test_lifting_returns_to_air_mode);
    RUN_TEST(test_sliding_wobble_stays_in_table_mode);
    RUN_TEST(test_one_sided_shove_wobble_stays_in_table_mode);
    RUN_TEST(test_gyro_bias_does_not_cause_exit);
    RUN_TEST(test_slow_twist_on_table_stays_in_table_mode);
    RUN_TEST(test_air_mode_produces_no_table_motion);
    RUN_TEST(test_resting_on_table_does_not_drift);
    RUN_TEST(test_tilted_table_does_not_drift);
    RUN_TEST(test_slide_right_moves_cursor_right);
    RUN_TEST(test_slide_forward_moves_cursor_up);
    RUN_TEST(test_diagonal_slide);
    RUN_TEST(test_no_drift_after_slide_stops);
    RUN_TEST(test_hard_stop_does_not_bounce_back);
    RUN_TEST(test_back_and_forth_returns_near_start);
    RUN_TEST(test_reset_motion_stops_movement);
    RUN_TEST(test_missing_deceleration_does_not_run_away);
    RUN_TEST(test_hand_resting_on_it_does_not_drift);
    RUN_TEST(test_settling_at_new_angle_after_slide_does_not_drift);
    RUN_TEST(test_table_only_enters_quickly_with_hand_on_it);
    RUN_TEST(test_table_only_lift_reports_lifted_then_resumes);
    RUN_TEST(test_table_only_slides_after_resume);
    RUN_TEST(test_table_only_does_not_resume_while_moving);
}
