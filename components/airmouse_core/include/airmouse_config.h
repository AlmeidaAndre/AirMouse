#pragma once

/* ---------------- Pins ---------------- */
#define PIN_I2C_SDA     4
#define PIN_I2C_SCL     5

/* ---------------- Timing ---------------- */
#define SAMPLE_HZ       500     /* sensor read rate (must match MPU-6050 config) */
#define REPORT_HZ       100     /* BLE mouse report rate */

/* ---------------- Motion tuning ---------------- */
#define SENS_PX_PER_DEG 8.0f    /* cursor pixels per degree of hand rotation (slow moves) */
#define ACCEL_K         150.0f  /* pointer acceleration knee in deg/s; lower = more acceleration */
#define DEADZONE_DPS    2.0f    /* ignore rotation slower than this (tremor / drift) */
#define SMOOTH_HZ       12.0f   /* gyro low-pass cutoff; lower = smoother but laggier */

/* Auto bias tracking while the device is still (fights slow gyro drift).
 * Set BIAS_TRACK_ALPHA to 0 to disable. */
#define BIAS_TRACK_ALPHA    0.0005f
#define BIAS_TRACK_MAX_DPS  1.0f

/* ---------------- Tap clicks ----------------
 * Tap the device (or the table it rests on) with a finger:
 *   2 taps = left click, 3 taps = right click. Single taps are ignored.
 * Set TAP_DEBUG to 1 and watch `idf.py monitor` to see tap peak values,
 * then pick a TAP_THRESHOLD_G between your hand-motion noise and your taps. */
#define TAP_THRESHOLD_G     0.6f   /* high-passed accel spike needed to count as a tap */
#define TAP_HP_CUTOFF_HZ    15.0f  /* removes gravity + normal hand motion */
#define TAP_REFRACTORY_MS   90     /* ignore ringing right after a tap */
#define TAP_WINDOW_MS       350    /* max gap between taps of one gesture */
#define TAP_MAX_GYRO_DPS    250.0f /* ignore "taps" during fast swings */
#define TAP_DEBUG           0

/* The cursor output is delayed this many reports (10 ms each) so the small jolt
 * a tap causes can be cancelled before it is sent. */
#define MOTION_DELAY_REPORTS 3

/* ---------------- Axis mapping ----------------
 * Gyro axis index: 0 = X, 1 = Y, 2 = Z.
 * Default: chip flat, its -Y axis pointing forward (the pointer head is on -Y).
 * If the cursor moves on the wrong axis, swap the indices;
 * if it moves the wrong way, flip the sign. */
#define YAW_AXIS    2
#define PITCH_AXIS  0
#define X_SIGN      (-1.0f)
#define Y_SIGN      (1.0f)

/* ---------------- BLE ---------------- */
#define DEVICE_NAME     "AirMouse"
#define MANUFACTURER    "DIY"
