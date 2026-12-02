#pragma once
#include "esp_err.h"

/* Initialise the I2C bus and wake the MPU-6050 (gyro ±500 dps, accel ±4 g, 500 Hz, DLPF ~184 Hz). */
esp_err_t mpu6050_init(int sda_pin, int scl_pin);

/* Read angular rate in deg/s (raw, no bias correction). g[0..2] = X, Y, Z. */
esp_err_t mpu6050_read_gyro(float g[3]);

/* Read acceleration in g. a[0..2] = X, Y, Z. */
esp_err_t mpu6050_read_accel(float a[3]);

/* Read accel (g) and gyro (deg/s) in a single I2C transaction. */
esp_err_t mpu6050_read_all(float a[3], float g[3]);
