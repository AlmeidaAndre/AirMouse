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

/* ---------------- Table (slide) mode - EXPERIMENTAL ----------------
 * Put the device down flat and keep it still for TABLE_ENTER_MS: it switches
 * to table mode, where SLIDING it moves the cursor (accelerometer integrated
 * into velocity, reset to zero whenever the device is still). Lifting or
 * tilting it switches back to air (gyro) mode.
 * Set TABLE_DEBUG 1 to log mode / noise / velocity while tuning. */
#define TABLE_MODE_ENABLE       1
/* AIR_MODE_ENABLE 0: table only. Lifting/tilting freezes the cursor (like
 * lifting an optical mouse); putting it down resumes within TABLE_RESUME_MS,
 * even with your hand on it. 1: lifting switches to gyro air pointing. */
#define AIR_MODE_ENABLE         0
#define TABLE_RESUME_MS         150
#define TABLE_DEBUG             1
#define TABLE_PX_PER_MM         6.0f   /* cursor px per mm slid (~150 DPI) */

/* Screen mapping in table mode (sensor axes in the table plane).
 * Pointer head on -Y: sliding forward = -Y (cursor up), right = -X. */
#define TABLE_X_AXIS            0
#define TABLE_Y_AXIS            1
#define TABLE_X_SIGN            (-1.0f)
#define TABLE_Y_SIGN            (1.0f)

#define TABLE_MAX_TILT_DEG      15.0f  /* "flat" = up axis within this of vertical */
#define TABLE_ENTER_MS          500    /* air mode on: flat + untouched this long -> table mode */
#define TABLE_ENTER_GYRO_DPS    1.0f   /* air mode on: stiller than any hand can hold */
#define TABLE_EXIT_TILT_DEG     8.0f   /* tilted this far (gyro-integrated) = "lifted"; sliding only wobbles <1 deg */
#define TABLE_EXIT_YAW_DPS      90.0f  /* fast twist also leaves table mode */

#define TABLE_ACC_LP_HZ         30.0f  /* accel smoothing before integration */
#define TABLE_ACC_DEADBAND_G    0.008f /* ignore smaller accelerations (noise) */
#define TABLE_HF_G              0.008f /* vibration level above which we're "moving" (measured: rest 0.002-0.005, sliding 0.01-0.05) */
#define TABLE_GREF_TRACK_S      1.0f   /* re-learn gravity with this time constant while accelerations are small ... */
#define TABLE_GREF_TRACK_MAX_G  0.03f  /* ... i.e. below this (the device may settle at a new angle after a slide) */
#define TABLE_ZUPT_ACC_G        0.012f /* "still" if accel is steady within this ... */
#define TABLE_ZUPT_GYRO_DPS     20.0f  /* ... and rotation below this (a hand resting on it wobbles ~10) ... */
#define TABLE_ZUPT_MS           50     /* ... for this long -> velocity = 0 */
#define TABLE_COAST_S           0.3f   /* with no acceleration, speed fades with this time constant (kills runaway) */
#define TABLE_MAX_SPEED         1.5f   /* m/s clamp */
#define TABLE_REV_FRAC          0.3f   /* hide end-of-slide backward bounce below this fraction of the peak speed */
#define TABLE_REV_HOLD_S        0.4f   /* after stopping, how long the slide's direction is remembered */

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
