
#ifndef IMU_SENSOR_H
#define IMU_SENSOR_H


#include "esp_err.h"


// Forward declaration of the opaque structure
typedef struct imu_dev_t imu;

typedef struct {
    float x;
    float y;
    float z;
} vec3_t;

typedef struct {
    vec3_t accel;
    vec3_t gyro;
} imu_data_t;

// Function prototypes
// Use SPI2_HOST as spi_host
imu* imu_sensor_create(int spi_host, int cs_pin);
esp_err_t imu_sensor_destroy(imu* sensor);
esp_err_t imu_sensor_read(imu *sensor, imu_data_t *out_data);


#endif