// IMU_SENSOR.H
#ifndef IMU_SENSOR_H
#define IMU_SENSOR_H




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

imu* imu_sensor_create(int host, int cs_pin); 
bool imu_sensor_destroy(imu* sensor);
bool imu_sensor_read(imu *sensor, imu_data_t *out_data);

#endif