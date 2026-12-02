idf_component_register(SRCS "main.c" "mpu6050.c" "esp_hid_gap.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_hid bt airmouse_core
                       PRIV_REQUIRES nvs_flash esp_driver_i2c)
