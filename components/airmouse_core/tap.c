/*
 * Multi-tap detection from the accelerometer.
 *
 * A finger tap is a short, sharp acceleration spike. Gravity and normal hand
 * motion are slow, so a high-pass filter removes them and leaves the spikes.
 * Spikes are counted; when no new spike arrives within TAP_WINDOW_MS the
 * count is turned into a gesture (2 = left, 3 = right).
 */
#include "tap.h"
#include <math.h>
#include "esp_log.h"
#include "airmouse_config.h"
#include "motion.h"

static const char *TAG = "tap";

static float s_lp[3];        /* low-passed accel (gravity + slow motion) */
static float s_alpha;
static bool s_primed;
static int s_count;
static uint32_t s_last_tap_ms;
static bool s_have_last_tap;
static float s_debug_peak;
static uint32_t s_debug_peak_ms;

void tap_init(float sample_hz)
{
    s_alpha = motion_lowpass_alpha(TAP_HP_CUTOFF_HZ, sample_hz);
    s_primed = false;
    s_count = 0;
    s_last_tap_ms = 0;
    s_have_last_tap = false;
    s_debug_peak = 0;
    s_debug_peak_ms = 0;
}

tap_result_t tap_update(const float a[3], float gyro_dps, uint32_t now_ms)
{
    tap_result_t r = { 0 };

    if (!s_primed) {
        for (int k = 0; k < 3; k++) s_lp[k] = a[k];
        s_primed = true;
        return r;
    }

    float mag2 = 0;
    for (int k = 0; k < 3; k++) {
        s_lp[k] += s_alpha * (a[k] - s_lp[k]);
        float hp = a[k] - s_lp[k];
        mag2 += hp * hp;
    }
    float mag = sqrtf(mag2);

#if TAP_DEBUG
    if (mag > s_debug_peak) {
        s_debug_peak = mag;
        s_debug_peak_ms = now_ms;
    }
    if (s_debug_peak > TAP_THRESHOLD_G * 0.3f && now_ms - s_debug_peak_ms > 100) {
        ESP_LOGI(TAG, "peak %.2f g (threshold %.2f)", s_debug_peak, TAP_THRESHOLD_G);
        s_debug_peak = 0;
    }
#else
    (void)s_debug_peak; (void)s_debug_peak_ms; (void)TAG;
#endif

    uint32_t since = now_ms - s_last_tap_ms;

    if (mag > TAP_THRESHOLD_G && gyro_dps < TAP_MAX_GYRO_DPS &&
        (!s_have_last_tap || since > TAP_REFRACTORY_MS)) {
        s_count++;
        s_last_tap_ms = now_ms;
        s_have_last_tap = true;
        since = 0;
        r.spike = true;
        ESP_LOGD(TAG, "tap %d (%.2f g)", s_count, mag);
    }

    if (s_count >= 3) {
        /* 3 is the longest gesture, so fire right away (no need to wait) */
        r.gesture = TAP_GESTURE_RIGHT;
        s_count = 0;
    } else if (s_count > 0 && since > TAP_WINDOW_MS) {
        if (s_count == 2) r.gesture = TAP_GESTURE_LEFT;
        s_count = 0;  /* a single tap is ignored */
    }

    r.busy = s_count > 0;
    return r;
}
