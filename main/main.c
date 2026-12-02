/*
 * AirMouse - ESP32-C3 + MPU-6050 BLE air mouse (ESP-IDF, NimBLE).
 *
 * The gyroscope's yaw/pitch rates drive the cursor directly (relative motion,
 * no integration), so drift stays small. Clicks come from accelerometer taps:
 * 2 taps = left click, 3 taps = right click.
 * Table mode: slide the device like a mouse (accelerometer). With
 * AIR_MODE_ENABLE, lifting it switches to gyro pointing; without (default),
 * lifting freezes the cursor like an optical mouse. BLE HID plumbing comes from the
 * ESP-IDF esp_hid_device example (esp_hid_gap.c).
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"

#include "esp_hidd.h"
#include "esp_hid_gap.h"

#include "airmouse_config.h"
#include "mpu6050.h"
#include "tap.h"
#include "motion.h"
#include "surface.h"

static const char *TAG = "airmouse";

static esp_hidd_dev_t *s_hid_dev;
static volatile bool s_connected;

/* ---------------- HID report map: 3 buttons, X, Y, wheel ---------------- */
static const uint8_t s_mouse_report_map[] = {
    0x05, 0x01,  // Usage Page (Generic Desktop)
    0x09, 0x02,  // Usage (Mouse)
    0xA1, 0x01,  // Collection (Application)
    0x09, 0x01,  //   Usage (Pointer)
    0xA1, 0x00,  //   Collection (Physical)
    0x05, 0x09,  //     Usage Page (Button)
    0x19, 0x01,  //     Usage Minimum (1)
    0x29, 0x03,  //     Usage Maximum (3)
    0x15, 0x00,  //     Logical Minimum (0)
    0x25, 0x01,  //     Logical Maximum (1)
    0x95, 0x03,  //     Report Count (3)
    0x75, 0x01,  //     Report Size (1)
    0x81, 0x02,  //     Input (Data,Var,Abs)
    0x95, 0x01,  //     Report Count (1)
    0x75, 0x05,  //     Report Size (5)
    0x81, 0x03,  //     Input (Const) - padding
    0x05, 0x01,  //     Usage Page (Generic Desktop)
    0x09, 0x30,  //     Usage (X)
    0x09, 0x31,  //     Usage (Y)
    0x09, 0x38,  //     Usage (Wheel)
    0x15, 0x81,  //     Logical Minimum (-127)
    0x25, 0x7F,  //     Logical Maximum (127)
    0x75, 0x08,  //     Report Size (8)
    0x95, 0x03,  //     Report Count (3)
    0x81, 0x06,  //     Input (Data,Var,Rel)
    0xC0,        //   End Collection
    0xC0,        // End Collection
};

static esp_hid_raw_report_map_t s_report_maps[] = {
    { .data = s_mouse_report_map, .len = sizeof(s_mouse_report_map) },
};

static esp_hid_device_config_t s_hid_config = {
    .vendor_id         = 0x16C0,
    .product_id        = 0x05DF,
    .version           = 0x0100,
    .device_name       = DEVICE_NAME,
    .manufacturer_name = MANUFACTURER,
    .serial_number     = "0001",
    .report_maps       = s_report_maps,
    .report_maps_len   = 1,
};

/* Called by esp_hid_gap.c once the link is encrypted, and by us on events. */
void ble_hid_task_start_up(void)
{
    ESP_LOGI(TAG, "host ready - sending reports");
    s_connected = true;
}

void ble_hid_task_shut_down(void)
{
    s_connected = false;
}

static void send_mouse(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel)
{
    uint8_t buf[4] = { buttons, (uint8_t)dx, (uint8_t)dy, (uint8_t)wheel };
    esp_hidd_dev_input_set(s_hid_dev, 0, 0, buf, sizeof(buf));
}

static void hidd_event_cb(void *handler_args, esp_event_base_t base, int32_t id, void *event_data)
{
    esp_hidd_event_data_t *param = (esp_hidd_event_data_t *)event_data;

    switch ((esp_hidd_event_t)id) {
    case ESP_HIDD_START_EVENT:
        ESP_LOGI(TAG, "advertising as \"%s\"", DEVICE_NAME);
        esp_hid_ble_gap_adv_start();
        break;
    case ESP_HIDD_CONNECT_EVENT:
        ESP_LOGI(TAG, "connected");
        break;
    case ESP_HIDD_CONTROL_EVENT:
        /* control = 1: exit suspend, 0: host suspended */
        if (param->control.control) {
            ble_hid_task_start_up();
        } else {
            ble_hid_task_shut_down();
        }
        break;
    case ESP_HIDD_DISCONNECT_EVENT:
        ESP_LOGI(TAG, "disconnected - advertising again");
        ble_hid_task_shut_down();
        esp_hid_ble_gap_adv_start();
        break;
    default:
        break;
    }
}

/* ---------------- Motion processing ---------------- */

static float s_bias[3];

static void calibrate_gyro(void)
{
    const int N = 400;
    float sum[3] = { 0 }, g[3];
    ESP_LOGI(TAG, "calibrating gyro - keep the device still...");
    for (int i = 0; i < N; i++) {
        if (mpu6050_read_gyro(g) == ESP_OK) {
            for (int k = 0; k < 3; k++) sum[k] += g[k];
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    for (int k = 0; k < 3; k++) s_bias[k] = sum[k] / N;
    ESP_LOGI(TAG, "gyro bias: %.2f %.2f %.2f dps", s_bias[0], s_bias[1], s_bias[2]);
}

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void mouse_task(void *arg)
{
    const float dt = 1.0f / SAMPLE_HZ;
    const float smooth_a = motion_lowpass_alpha(SMOOTH_HZ, SAMPLE_HZ);
    const int samples_per_report = SAMPLE_HZ / REPORT_HZ;

    float fx = 0, fy = 0;       /* filtered rates (deg/s) */
    float accx = 0, accy = 0;   /* pixels accumulated, incl. sub-pixel remainder */
    int8_t delay_dx[MOTION_DELAY_REPORTS + 1] = { 0 };
    int8_t delay_dy[MOTION_DELAY_REPORTS + 1] = { 0 };
    int delay_idx = 0;
    uint32_t freeze_until = 0;
    uint8_t click_release_pending = 0;
    int sample_n = 0;
    static surface_t surf;
    input_mode_t mode = INPUT_MODE_AIR;
    uint32_t debug_n = 0;

    tap_init(SAMPLE_HZ);
    surface_init(&surf, SAMPLE_HZ, AIR_MODE_ENABLE);

    TickType_t wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000 / SAMPLE_HZ);

    for (;;) {
        vTaskDelayUntil(&wake, period);
        uint32_t t = now_ms();

        float a[3], g[3];
        if (mpu6050_read_all(a, g) != ESP_OK) continue;

        float gmag = 0;
        bool still = true;
        for (int k = 0; k < 3; k++) {
            g[k] -= s_bias[k];
            gmag += g[k] * g[k];
            if (fabsf(g[k]) > BIAS_TRACK_MAX_DPS) still = false;
        }
        gmag = sqrtf(gmag);

        /* ---- air / table mode ---- */
        float table_px[2];
        input_mode_t new_mode = surface_update(&surf, a, g, table_px);
        if (new_mode != mode) {
            const char *air_name = AIR_MODE_ENABLE ? "air mode" : "lifted - cursor frozen";
            if (new_mode == INPUT_MODE_AIR && surf.exit_reason) {
                ESP_LOGI(TAG, "%s (%s %.1f)", air_name, surf.exit_reason, surf.exit_value);
            } else {
                ESP_LOGI(TAG, "%s", new_mode == INPUT_MODE_TABLE ? "table mode" : air_name);
            }
            mode = new_mode;
            accx = accy = 0;
            fx = fy = 0;
            tap_init(SAMPLE_HZ);  /* tap input changes with the mode */
        }
#if TABLE_DEBUG
        if (++debug_n % (SAMPLE_HZ / 5) == 0) {
            ESP_LOGI("table", "%s hf=%.3f vmax=%.3f %.3f m/s gmax=%.1f %.1f %.1f tilt=%+.1f %+.1f",
                     mode == INPUT_MODE_TABLE ? "TABLE" : "air", surf.e_lp,
                     surf.vmax_win[0], surf.vmax_win[1],
                     surf.gmax_win[0], surf.gmax_win[1], surf.gmax_win[2],
                     surf.tilt_deg[0], surf.tilt_deg[1]);
            surf.gmax_win[0] = surf.gmax_win[1] = surf.gmax_win[2] = 0;
            surf.vmax_win[0] = surf.vmax_win[1] = 0;
        }
#else
        (void)debug_n;
#endif

        /* ---- tap gestures ---- */
        /* On the table, sliding jolts the device sideways; a finger tap on top
         * pushes it down. So in table mode only the up axis counts for taps. */
        float a_tap[3] = { a[0], a[1], a[2] };
        if (mode == INPUT_MODE_TABLE) {
            for (int k = 0; k < 3; k++) {
                if (k != YAW_AXIS) a_tap[k] = surf.g_ref[k];
            }
        }
        tap_result_t tap = tap_update(a_tap, gmag, t);
        bool freeze = tap.busy || tap.spike || (int32_t)(t - freeze_until) < 0;
        if (tap.spike) {
            freeze_until = t + TAP_REFRACTORY_MS;
            /* cancel the jolt the tap caused, including motion not yet sent */
            accx = accy = 0;
            memset(delay_dx, 0, sizeof(delay_dx));
            memset(delay_dy, 0, sizeof(delay_dy));
            surface_reset_motion(&surf);
        }

        if (still && !freeze && BIAS_TRACK_ALPHA > 0) {
            for (int k = 0; k < 3; k++) s_bias[k] += BIAS_TRACK_ALPHA * g[k];
        }

        /* ---- cursor motion ---- */
        fx += smooth_a * (X_SIGN * g[YAW_AXIS] - fx);
        fy += smooth_a * (Y_SIGN * g[PITCH_AXIS] - fy);
        if (freeze) {
            accx = accy = 0;
        } else if (mode == INPUT_MODE_TABLE) {
            accx += table_px[0];
            accy += table_px[1];
        } else if (!AIR_MODE_ENABLE) {
            accx = accy = 0;  /* lifted: like an optical mouse, don't move */
        } else {
            accx += motion_shape(fx) * dt;
            accy += motion_shape(fy) * dt;
        }

        if (!s_connected) {
            accx = accy = 0;
            click_release_pending = 0;
            continue;
        }

        /* clicks go out immediately */
        if (tap.gesture != TAP_NONE) {
            uint8_t btn = tap.gesture == TAP_GESTURE_LEFT ? 0x01 : 0x02;
            ESP_LOGI(TAG, "%s click", btn == 0x01 ? "left" : "right");
            send_mouse(btn, 0, 0, 0);
            click_release_pending = 1;
            sample_n = 0;  /* release on the next report slot */
            continue;
        }

        if (++sample_n < samples_per_report) continue;
        sample_n = 0;

        if (click_release_pending) {
            send_mouse(0, 0, 0, 0);
            click_release_pending = 0;
        }

        /* push newest motion into the delay line, send the oldest */
        delay_dx[delay_idx] = motion_take_int8(&accx);
        delay_dy[delay_idx] = motion_take_int8(&accy);
        delay_idx = (delay_idx + 1) % (MOTION_DELAY_REPORTS + 1);
        int8_t dx = delay_dx[delay_idx];
        int8_t dy = delay_dy[delay_idx];
        if (dx || dy) send_mouse(0, dx, dy, 0);
    }
}

/* ---------------- Setup ---------------- */

static void nimble_host_task(void *param)
{
    nimble_port_run();  /* returns only when nimble_port_stop() is called */
    nimble_port_freertos_deinit();
}

void ble_store_config_init(void);

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* NimBLE logs 3 INFO lines per mouse report ("GATT procedure initiated:
     * notify", ...). Keep only its warnings/errors; our own logs report
     * advertising/connect state. */
    esp_log_level_set("NimBLE", ESP_LOG_WARN);

    ESP_ERROR_CHECK(mpu6050_init(PIN_I2C_SDA, PIN_I2C_SCL));
    calibrate_gyro();

    ESP_ERROR_CHECK(esp_hid_gap_init(HIDD_BLE_MODE));
    ESP_ERROR_CHECK(esp_hid_ble_gap_adv_init(ESP_HID_APPEARANCE_MOUSE, s_hid_config.device_name));
    ESP_ERROR_CHECK(esp_hidd_dev_init(&s_hid_config, ESP_HID_TRANSPORT_BLE, hidd_event_cb, &s_hid_dev));
    ESP_ERROR_CHECK(esp_hidd_dev_battery_set(s_hid_dev, 100));

    ble_store_config_init();
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    nimble_port_freertos_init(nimble_host_task);

    xTaskCreate(mouse_task, "mouse", 4096, NULL, 5, NULL);
}
