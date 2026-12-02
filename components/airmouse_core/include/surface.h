#pragma once
#include <stdbool.h>

/* Air (gyro pointing) vs table (slide) mode detection, and table-mode motion
 * from the accelerometer. Pure logic: no hardware, unit-tested on the host. */

typedef enum {
    INPUT_MODE_AIR = 0,   /* lifted: gyro pointing, or frozen if air mode is off */
    INPUT_MODE_TABLE,
} input_mode_t;

typedef struct {
    float dt;
    float a_lp_alpha, a_slow_alpha, e_alpha, peak_decay;
    float a_lp[3];     /* smoothed accel (g) */
    float a_slow[3];   /* slow accel: gravity estimate while in air mode */
    float a_mid[3];    /* 10 Hz accel: "is it steady?" reference */
    float a_mid_alpha;
    float e_lp;        /* high-frequency vibration level (g) */
    float g_ref[3];    /* gravity reference in table mode (g) */
    float v[2];        /* screen-frame velocity (m/s) */
    float peak[2];     /* current slide's peak speed per axis (m/s) */
    int sign[2];       /* current slide's direction per axis */
    float tilt_deg[2]; /* pitch/roll since entering table mode (leaky, deg) */
    float tilt_leak;
    float coast_decay;
    float gref_alpha;
    int enter_n, still_n;
    bool primed;
    input_mode_t mode;
    bool air_enabled;
    /* diagnostics: why table mode was last left */
    const char *exit_reason;
    float exit_value;
    float gmax_win[3];  /* max |gyro| per axis since last read (debug) */
    float vmax_win[2];  /* max |velocity| per axis since last read (debug) */
} surface_t;

/* air_enabled = false: table-only device. Being lifted is still reported as
 * INPUT_MODE_AIR, but the device returns to table mode as soon as it's put
 * down, even with a hand on it. */
void surface_init(surface_t *s, float sample_hz, bool air_enabled);

/* Zero the table-mode velocity (e.g. after a tap jolted the device). */
void surface_reset_motion(surface_t *s);

/* Feed one sample: accel in g, bias-corrected gyro in deg/s.
 * px[0], px[1] receive the cursor motion (pixels, screen x / y) for this
 * sample; they are only non-zero in table mode. Returns the current mode. */
input_mode_t surface_update(surface_t *s, const float a[3], const float g[3], float px[2]);
