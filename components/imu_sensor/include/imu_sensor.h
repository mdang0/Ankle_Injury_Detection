
#ifndef IMU_SENSOR_H
#define IMU_SENSOR_H



// Forward declaration of the opaque structure
typedef struct IMUSensor imu;

// Function prototypes
imu* imu_sensor_create(int cs_pin);
void imu_sensor_destroy(imu* sensor);
float imu_sensor_read(imu *sensor);
void imu_sensor_update(imu *sensor);


#endif