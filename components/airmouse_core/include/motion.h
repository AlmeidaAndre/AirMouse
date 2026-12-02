#pragma once
#include <stdint.h>

/* deg/s -> pixels/s, with deadzone and acceleration curve. */
float motion_shape(float rate_dps);

/* Take the whole-pixel part of *rem (clamped to ±127) and leave the
 * sub-pixel remainder in *rem so no motion is lost between reports. */
int8_t motion_take_int8(float *rem);

/* First-order low-pass coefficient for cutoff_hz at sample_hz. */
float motion_lowpass_alpha(float cutoff_hz, float sample_hz);
