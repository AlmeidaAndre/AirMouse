#include "mpu6050.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define MPU_ADDR          0x68   /* 0x69 if AD0 is pulled high */
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_GYRO_XOUT_H   0x43
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

#define GYRO_LSB_PER_DPS  65.5f    /* ±500 dps */
#define ACCEL_LSB_PER_G   8192.0f  /* ±4 g */
#define I2C_TIMEOUT_MS    20

static const char *TAG = "mpu6050";
static i2c_master_dev_handle_t s_dev;

static esp_err_t write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t read_regs(uint8_t reg, uint8_t *out, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, out, len, I2C_TIMEOUT_MS);
}

esp_err_t mpu6050_init(int sda_pin, int scl_pin)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1,                   /* auto-select */
        .sda_io_num = sda_pin,
        .scl_io_num = scl_pin,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true, /* GY-521 boards also have 4.7k pull-ups */
    };
    i2c_master_bus_handle_t bus;
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus);
    if (err != ESP_OK) return err;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU_ADDR,
        .scl_speed_hz = 400000,
    };
    err = i2c_master_bus_add_device(bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) return err;

    uint8_t who = 0;
    err = read_regs(REG_WHO_AM_I, &who, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "no response at 0x%02x - check wiring", MPU_ADDR);
        return err;
    }
    ESP_LOGI(TAG, "WHO_AM_I = 0x%02x", who); /* 0x68 genuine; clones may report 0x70/0x72/0x98 */

    if ((err = write_reg(REG_PWR_MGMT_1, 0x80)) != ESP_OK) return err; /* reset */
    vTaskDelay(pdMS_TO_TICKS(100));
    if ((err = write_reg(REG_PWR_MGMT_1, 0x01)) != ESP_OK) return err; /* wake, PLL w/ gyro X clock */
    if ((err = write_reg(REG_CONFIG, 0x01)) != ESP_OK) return err;     /* DLPF ~184 Hz (keeps tap spikes), 1 kHz rate */
    if ((err = write_reg(REG_SMPLRT_DIV, 0x01)) != ESP_OK) return err; /* 500 Hz output */
    if ((err = write_reg(REG_GYRO_CONFIG, 0x08)) != ESP_OK) return err;  /* ±500 dps */
    if ((err = write_reg(REG_ACCEL_CONFIG, 0x08)) != ESP_OK) return err; /* ±4 g */
    vTaskDelay(pdMS_TO_TICKS(50));
    return ESP_OK;
}

static esp_err_t read_vec(uint8_t reg, float scale, float v[3])
{
    uint8_t b[6];
    esp_err_t err = read_regs(reg, b, sizeof(b));
    if (err != ESP_OK) return err;
    for (int i = 0; i < 3; i++) {
        v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]) / scale;
    }
    return ESP_OK;
}

esp_err_t mpu6050_read_gyro(float g[3])
{
    return read_vec(REG_GYRO_XOUT_H, GYRO_LSB_PER_DPS, g);
}

esp_err_t mpu6050_read_accel(float a[3])
{
    return read_vec(REG_ACCEL_XOUT_H, ACCEL_LSB_PER_G, a);
}

esp_err_t mpu6050_read_all(float a[3], float g[3])
{
    /* ACCEL(6) TEMP(2) GYRO(6) in one burst */
    uint8_t b[14];
    esp_err_t err = read_regs(REG_ACCEL_XOUT_H, b, sizeof(b));
    if (err != ESP_OK) return err;
    for (int i = 0; i < 3; i++) {
        a[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]) / ACCEL_LSB_PER_G;
        g[i] = (int16_t)((b[8 + 2 * i] << 8) | b[8 + 2 * i + 1]) / GYRO_LSB_PER_DPS;
    }
    return ESP_OK;
}
