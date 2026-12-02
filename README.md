# AirMouse

BLE air mouse: ESP32-C3 + MPU-6050, ESP-IDF v6.1 (NimBLE).
Slide it on the table like a mouse (accelerometer, experimental), or point it in the air
(gyro yaw/pitch). Accelerometer taps -> clicks (2 taps = left, 3 taps = right).
Pairs as a normal Bluetooth mouse ("AirMouse"), no passkey.

## Wiring

| MPU-6050 | ESP32-C3 |
|----------|----------|
| VCC      | 3V3      |
| GND      | GND      |
| SDA      | GPIO 4   |
| SCL      | GPIO 5   |

No buttons needed.

## Build & flash

```sh
# activate your ESP-IDF v6.x environment first, e.g.
#   . $IDF_PATH/export.sh   (or your installer's activate script)
idf.py set-target esp32c3     # first time only
idf.py build flash monitor
```

Keep the device still for ~2 s after power-on (gyro calibration).

## Modes

- **Table mode (default):** slide the device on a flat surface. Velocity comes from
  integrating the accelerometer and is reset whenever the device rests, so slow, gentle
  slides are weaker than with an optical sensor. Lifting it freezes the cursor.
- **Air mode:** set `AIR_MODE_ENABLE 1`. Lifting the device then switches to gyro pointing.
- `TABLE_DEBUG 1` logs mode, vibration level, peak speed and tilt 5× per second for tuning.

## Tuning

Everything lives in `components/airmouse_core/include/airmouse_config.h`: pins, sensitivity, acceleration,
deadzone, smoothing, tap threshold/timing, axis mapping. Wrong axis -> swap `YAW_AXIS`/`PITCH_AXIS`;
wrong direction -> flip `X_SIGN`/`Y_SIGN`.

Tap tuning: set `TAP_DEBUG 1`, flash, run `idf.py monitor`, and watch the `peak` values
while you move the mouse normally vs. tap it. Set `TAP_THRESHOLD_G` between the two.

## Files

- `main/main.c` - HID setup, motion processing, mouse loop
- `components/airmouse_core/` - hardware-independent logic (unit-tested on the host):
  `tap.c` tap gesture detection, `motion.c` cursor curve / sub-pixel accumulation, `airmouse_config.h`
- `enclosure/` - 3D-printable clip-on pod for a Redmi Buds 6 Play case (see enclosure/README.md)
- `host_test/` - Unity tests for `airmouse_core`, run on your PC (IDF linux target)
- `main/mpu6050.c/.h` - I2C driver (new `i2c_master` API)
- `main/esp_hid_gap.c/.h` - BLE GAP/advertising, copied from the IDF `esp_hid_device`
  example; patched for Just Works pairing and endless advertising
- `sdkconfig.defaults` - NimBLE + HID service, bond persistence, 1 kHz tick

## Unit tests (run on the PC, no board needed)

One-time prerequisite for the IDF linux target: `sudo apt install libbsd-dev`

```sh
cd host_test
idf.py --preview set-target linux   # first time only
idf.py build
./build/airmouse_host_test.elf      # exit code = number of failures
```

## License

MIT, see [LICENSE](LICENSE). `main/esp_hid_gap.c/.h` come from Espressif's
ESP-IDF examples and are Unlicense / CC0.
