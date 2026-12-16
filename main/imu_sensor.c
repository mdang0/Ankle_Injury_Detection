//IMU_sensor.c

#include "imu_sensor.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>


//define actual structures in header
struct IMUSensor{
    float data;

  
};

imu* imu_sensor_create(void){
    imu *sensor = malloc(sizeof(imu));
    if (sensor != NULL) {
        sensor->data = 0.0;
    }
    return sensor;
};

void imu_sensor_destroy(imu *sensor){
    free(sensor);
};

float imu_sensor_read(imu *sensor) {
    return sensor->data;
};

void imu_sensor_update(imu *sensor) {
    //refresh or retrieve data each SCLK rising edge
    sensor->data += 0.5;
}
