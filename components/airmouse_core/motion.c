#include "motion.h"
#include <math.h>
#include "airmouse_config.h"

float motion_shape(float rate_dps)
{
    float a = fabsf(rate_dps);
    if (a < DEADZONE_DPS) return 0.0f;
    a -= DEADZONE_DPS;
    return copysignf(SENS_PX_PER_DEG * a * (1.0f + a / ACCEL_K), rate_dps);
}

int8_t motion_take_int8(float *rem)
{
    float v = *rem;
    if (v > 127.0f) v = 127.0f;
    if (v < -127.0f) v = -127.0f;
    int8_t out = (int8_t)v;  /* truncates toward zero */
    *rem -= out;
    return out;
}

float motion_lowpass_alpha(float cutoff_hz, float sample_hz)
{
    float dt = 1.0f / sample_hz;
    float rc = 1.0f / (2.0f * (float)M_PI * cutoff_hz);
    return dt / (rc + dt);
}
