// KINEMATICS.C

#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include "kinematics.h"
#include "imu_sensor.h"


typedef struct {
    float q0, q1, q2, q3; //Current 3D orientation (init to 1, 0, 0, 0)
    float beta;
} filter_state_t;

struct ankle_tracker_s {
    filter_state_t *shin_state;
    filter_state_t *foot_state;
    float offset_q[4]; //neutral standing pose offset [w,x,y,z]
    bool is_calibrated;
};



float calc_acc(float ax, float ay, float az) {
    float total_ag = sqrtf((ax * ax )+ (ay * ay) + (az * az));
    float linear_ag = total_ag - 1.0f; //ignore the constant gravity the IMU uses

    return linear_ag * 9.80665f;
}

float calc_real_angle(shin_state, shin, foot_state, foot) {
    
}