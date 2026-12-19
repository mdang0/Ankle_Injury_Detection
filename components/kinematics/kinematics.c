// KINEMATICS.C

#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include "kinematics.h"

float calc_acc(float ax, float ay, float az) {
    float total_ag = sqrtf((ax * ax )+ (ay * ay) + (az * az));
    float linear_ag = total_ag - 1.0f; //ignore the constant gravity the IMU uses

    return linear_ag * 9.80665f;
}

float calc_real_angle(float gx1, float gy1, float gz1, float gx2, float gy2, float gz2) {
    
}