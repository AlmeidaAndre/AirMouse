/*
 * Table (slide) mode from the accelerometer.
 *
 * Sliding on a table is pure translation, which the gyro can't see. The
 * accelerometer minus gravity gives the sliding acceleration; integrating it
 * once gives velocity, and velocity * dt is the cursor step. Integration
 * drifts, so:
 *   - small accelerations are ignored (deadband),
 *   - velocity is reset whenever the device is still ("zero-velocity update"),
 *   - the backward bounce at the end of a slide (integration error while
 *     decelerating) is suppressed unless it's a real reversal.
 */
#include "surface.h"
#include <math.h>
#include <string.h>
#include "airmouse_config.h"
#include "motion.h"

#define G_MS2   9.80665f
#define UP_AXIS YAW_AXIS
#define TILT_A  ((YAW_AXIS + 1) % 3)
#define TILT_B  ((YAW_AXIS + 2) % 3)

void surface_init(surface_t *s, float sample_hz, bool air_enabled)
{
    memset(s, 0, sizeof(*s));
    s->air_enabled = air_enabled;
    s->dt = 1.0f / sample_hz;
    s->a_lp_alpha = motion_lowpass_alpha(TABLE_ACC_LP_HZ, sample_hz);
    s->a_slow_alpha = motion_lowpass_alpha(2.0f, sample_hz);
    s->a_mid_alpha = motion_lowpass_alpha(10.0f, sample_hz);
    s->e_alpha = motion_lowpass_alpha(5.0f, sample_hz);
    s->peak_decay = expf(-s->dt / TABLE_REV_HOLD_S);
    s->tilt_leak = expf(-s->dt / 1.0f);  /* forget slow gyro bias drift */
    s->coast_decay = expf(-s->dt / TABLE_COAST_S);
    s->gref_alpha = 1.0f - expf(-s->dt / TABLE_GREF_TRACK_S);
    s->mode = INPUT_MODE_AIR;
}

void surface_reset_motion(surface_t *s)
{
    for (int i = 0; i < 2; i++) {
        s->v[i] = 0;
        s->peak[i] = 0;
        s->sign[i] = 0;
    }
    s->still_n = 0;
}

static bool is_flat(const float a[3], float max_deg)
{
    float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (n < 0.5f) return false;  /* free fall / garbage */
    return fabsf(a[UP_AXIS]) / n > cosf(max_deg * (float)M_PI / 180.0f);
}

/* Returns the velocity to output on axis i, hiding small reversals. */
static float suppress_reversal(surface_t *s, int i)
{
    float v = s->v[i];
    float av = fabsf(v);
    int sg = v > 0 ? 1 : (v < 0 ? -1 : 0);
    float out = v;

    if (sg != 0) {
        if (s->sign[i] != 0 && sg != s->sign[i]) {
            if (av < TABLE_REV_FRAC * s->peak[i]) {
                out = 0;                 /* deceleration overshoot */
            } else {
                s->sign[i] = sg;         /* real change of direction */
                s->peak[i] = av;
            }
        } else if (av >= s->peak[i]) {
            s->sign[i] = sg;
            s->peak[i] = av;
        }
    }
    return out;
}

/* The slide's direction memory fades only while the device rests, so the
 * leftover backward velocity right after a stop stays suppressed. */
static void decay_peaks(surface_t *s)
{
    for (int i = 0; i < 2; i++) {
        s->peak[i] *= s->peak_decay;
        if (s->peak[i] < 1e-4f) s->sign[i] = 0;
    }
}

input_mode_t surface_update(surface_t *s, const float a[3], const float g[3], float px[2])
{
    px[0] = px[1] = 0;

    if (!s->primed) {
        for (int k = 0; k < 3; k++) s->a_lp[k] = s->a_slow[k] = s->a_mid[k] = s->g_ref[k] = a[k];
        s->primed = true;
        return s->mode;
    }

    float hf2 = 0, gmax = 0;
    for (int k = 0; k < 3; k++) {
        s->a_lp[k] += s->a_lp_alpha * (a[k] - s->a_lp[k]);
        s->a_slow[k] += s->a_slow_alpha * (a[k] - s->a_slow[k]);
        s->a_mid[k] += s->a_mid_alpha * (a[k] - s->a_mid[k]);
        float d = a[k] - s->a_lp[k];
        hf2 += d * d;
        if (fabsf(g[k]) > gmax) gmax = fabsf(g[k]);
    }
    s->e_lp += s->e_alpha * (sqrtf(hf2) - s->e_lp);

    /* ---------- air mode: look for "resting flat on a table" ---------- */
    if (s->mode == INPUT_MODE_AIR) {
        /* With air mode on, a hand-held device must never be mistaken for one
         * on the table: require it to be untouched. Table-only: resume as soon
         * as it's down and steady, hand on it or not. */
        float enter_gyro = s->air_enabled ? TABLE_ENTER_GYRO_DPS : TABLE_ZUPT_GYRO_DPS;
        float enter_ms = s->air_enabled ? TABLE_ENTER_MS : TABLE_RESUME_MS;
        bool calm = TABLE_MODE_ENABLE &&
                    gmax < enter_gyro &&
                    s->e_lp < TABLE_HF_G &&
                    is_flat(s->a_slow, TABLE_MAX_TILT_DEG);
        for (int k = 0; k < 3 && calm; k++) {
            if (fabsf(s->a_lp[k] - s->a_mid[k]) > TABLE_ZUPT_ACC_G) calm = false;
        }
        s->enter_n = calm ? s->enter_n + 1 : 0;
        if (s->enter_n * s->dt * 1000.0f >= enter_ms) {
            s->mode = INPUT_MODE_TABLE;
            for (int k = 0; k < 3; k++) s->g_ref[k] = s->a_mid[k];
            s->tilt_deg[0] = s->tilt_deg[1] = 0;
            surface_reset_motion(s);
        }
        return s->mode;
    }

    /* ---------- table mode: lifted / tilted -> back to air ---------- */
    for (int k = 0; k < 3; k++) {
        if (fabsf(g[k]) > s->gmax_win[k]) s->gmax_win[k] = fabsf(g[k]);
    }
    const char *why = NULL;
    float val = 0;
    /* Lifting tilts the device by many degrees; sliding only makes it wobble
     * briefly, so use the tilt ANGLE, not the rate. */
    s->tilt_deg[0] = s->tilt_deg[0] * s->tilt_leak + g[TILT_A] * s->dt;
    s->tilt_deg[1] = s->tilt_deg[1] * s->tilt_leak + g[TILT_B] * s->dt;
    if (fabsf(s->tilt_deg[0]) > TABLE_EXIT_TILT_DEG) { why = "tilt A deg"; val = s->tilt_deg[0]; }
    else if (fabsf(s->tilt_deg[1]) > TABLE_EXIT_TILT_DEG) { why = "tilt B deg"; val = s->tilt_deg[1]; }
    else if (fabsf(g[UP_AXIS]) > TABLE_EXIT_YAW_DPS) { why = "yaw dps"; val = g[UP_AXIS]; }
    else if (!is_flat(s->a_slow, TABLE_MAX_TILT_DEG + 10.0f)) { why = "not flat"; val = 0; }
    if (why) {
        s->exit_reason = why;
        s->exit_value = val;
        s->mode = INPUT_MODE_AIR;
        s->enter_n = 0;
        surface_reset_motion(s);
        return s->mode;
    }

    /* ---------- table mode: sliding ---------- */
    const int axis[2] = { TABLE_X_AXIS, TABLE_Y_AXIS };
    const float sign[2] = { TABLE_X_SIGN, TABLE_Y_SIGN };

    /* "Still" = no vibration, little rotation and a steady accelerometer.
     * Deliberately NOT relative to g_ref: after a slide the device may rest
     * at a slightly different angle, which shifts gravity on X/Y. */
    bool still = gmax < TABLE_ZUPT_GYRO_DPS && s->e_lp < TABLE_HF_G;
    bool small = gmax < TABLE_ZUPT_GYRO_DPS;
    for (int k = 0; k < 3; k++) {
        if (fabsf(s->a_lp[k] - s->a_mid[k]) > TABLE_ZUPT_ACC_G) still = false;
        if (fabsf(s->a_lp[k] - s->g_ref[k]) > TABLE_GREF_TRACK_MAX_G) small = false;
    }
    /* keep re-learning gravity while accelerations are small */
    if (small) {
        for (int k = 0; k < 3; k++) s->g_ref[k] += s->gref_alpha * (s->a_lp[k] - s->g_ref[k]);
    }

    float lin[2];
    for (int i = 0; i < 2; i++) {
        float d = s->a_lp[axis[i]] - s->g_ref[axis[i]];
        lin[i] = fabsf(d) < TABLE_ACC_DEADBAND_G ? 0.0f : sign[i] * d * G_MS2;
    }

    s->still_n = still ? s->still_n + 1 : 0;
    if (s->still_n * s->dt * 1000.0f >= TABLE_ZUPT_MS) {
        /* zero-velocity update; also refine gravity (table may be tilted) */
        s->v[0] = s->v[1] = 0;
        for (int k = 0; k < 3; k++) s->g_ref[k] += 0.05f * (s->a_lp[k] - s->g_ref[k]);
        decay_peaks(s);
        return s->mode;
    }

    for (int i = 0; i < 2; i++) {
        if (lin[i] == 0.0f) {
            /* coasting: a real slide always decelerates; leftover speed with no
             * acceleration is integration error, so let it fade out */
            s->v[i] *= s->coast_decay;
        }
        s->v[i] += lin[i] * s->dt;
        if (s->v[i] > TABLE_MAX_SPEED) s->v[i] = TABLE_MAX_SPEED;
        if (s->v[i] < -TABLE_MAX_SPEED) s->v[i] = -TABLE_MAX_SPEED;
        if (fabsf(s->v[i]) > s->vmax_win[i]) s->vmax_win[i] = fabsf(s->v[i]);
        px[i] = suppress_reversal(s, i) * s->dt * 1000.0f * TABLE_PX_PER_MM;
    }
    return s->mode;
}
