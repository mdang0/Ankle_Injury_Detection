idf_component_register(
    SRCS "imu_sensor.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio esp_driver_spi
)