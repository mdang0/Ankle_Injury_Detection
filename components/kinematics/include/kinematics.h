#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <stdlib.h>
#include "imu_sensor.h"
typedef struct kinematics kin_t;

typedef struct {
    float roll;
    float pitch;
    float yaw;
} ankle_angles_t;

typedef struct ankle_tracker *ankle_tracker_t;

ankle_tracker_t kinematics_create(float beta);
void kinematics_destroy(ankle_tracker_t tracker);
void kinematics_calibrate_neutral(ankle_tracker_t tracker);

bool kinematics_update (
    ankle_tracker_t tracker,
    const imu_data_t *shin,
    const imu_data_t *foot,
    float dt, 
    ankle_angles_t *out_angles
);

float calc_acc(float ax, float ay, float az);
float calc_real_angle(float gx1, float gy1, float gz1, float gx2, float gy2, float gz2);
kin_t *align_rel_gnd();

#endif