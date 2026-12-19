#ifndef KINEMATICS_H
#define KINEMATICS_H

typedef struct kinematics kin;

float calc_acc(float ax, float ay, float az);
float calc_real_angle(float gx1, float gy1, float gz1, float gx2, float gy2, float gz2);
kin *align_rel_gnd();

#endif