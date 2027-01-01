#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <stdlib.h>
#include "imu_sensor.h"

typedef struct {
    float roll;
    float pitch;
    float yaw;
    float roll_vel;
    float pitch_vel;
    bool threshold_reached;
} ankle_angles_t;

typedef struct ankle_tracker_t *ankle_tracker;

ankle_tracker tracker_create(float beta);
void tracker_destroy(ankle_tracker tracker);
bool tracker_calibrate(ankle_tracker tracker);
void tracker_set_beta(ankle_tracker tracker, float beta);

bool tracker_update (
    ankle_tracker tracker,
    const imu_data_t *shin,
    const imu_data_t *foot,
    float dt, 
    ankle_angles_t *out_angles
);


#endif