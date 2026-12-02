#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    TAP_NONE = 0,
    TAP_GESTURE_LEFT,   /* 2 taps */
    TAP_GESTURE_RIGHT,  /* 3 taps */
} tap_gesture_t;

typedef struct {
    tap_gesture_t gesture;  /* completed gesture this sample, if any */
    bool spike;             /* a tap spike happened this sample (cancel cursor jolt) */
    bool busy;              /* a tap sequence is in progress (keep cursor frozen) */
} tap_result_t;

void tap_init(float sample_hz);

/* Feed one sample: accel in g, gyro magnitude in deg/s, timestamp in ms. */
tap_result_t tap_update(const float a[3], float gyro_dps, uint32_t now_ms);
