// KINEMATICS.C

#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <assert.h>
#include "kinematics.h"
#include "imu_sensor.h"

typedef struct {
    float w, x, y, z;
} quat_t; //quaternion 

typedef struct {
    quat_t q; //Current 3D orientation 
    float beta;
} madgwick_t;


struct ankle_tracker_t {
    madgwick_t shin_state;
    madgwick_t foot_state;
    quat_t offset_q; //neutral standing pose offset [w,x,y,z]
    bool is_calibrated;

    //velocity state variables
    bool first_sample;
    float prev_roll;
    float prev_pitch;
    float filtered_roll_vel;
    float filtered_pitch_vel;
};
#define RAD_TO_DEG 57.295779513082320876f
#define HARD_ROLL_THRESH_DEG 25.0f
#define EARLY_ROLL_THRESH_DEG 15.0f
#define ROLL_VEL_THRESH_DPS 100.0f
#define VEL_EMA_ALPHA 0.4f

// Verify all 6 sensor floats are real numbers (SAFETY)
static inline bool imu_data_is_finite(const imu_data_t *d) {
    return (isfinite(d->gyro.x) && isfinite(d->gyro.y) && isfinite(d->gyro.z)
            && isfinite(d->accel.x) && isfinite(d->accel.y) && isfinite(d->accel.z)); 
}

// ---- Quaternion Helpers-----

// Inverse rotation for unit quaternion (q*)
static inline quat_t quat_conjugate(quat_t q){
    return (quat_t){q.w, -q.x, -q.y, -q.z};
}

// Hamilton Product (a x b) to combine two rotations
static inline quat_t quat_multiply(quat_t a, quat_t b) { 
    quat_t res;
    res.w = a.w * b.w - a.x * b.x - a.y * b.y- a.z * b.z;
    res.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    res.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    res.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return res;
}
// Normalize quaternion back to len 1 to represent pure 3D rotation 
static inline quat_t quat_normalize(quat_t q) {
    float norm= sqrtf(q.w *q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (norm > 0.0f) {
        float inv = 1.0f / norm;
        q.w *= inv;
        q.x *= inv;
        q.y *= inv;
        q.z *= inv;
    }
    return q;
}

// ---6-DoF Madgwick Update Filter ---

static void madgwick_update(madgwick_t *f, float dt, const vec3_t *gyro, const vec3_t *accel ){
    float q0 = f->q.w, q1 = f->q.x, q2 = f->q.y, q3 = f->q.z;
    float gx = gyro->x, gy = gyro->y, gz = gyro->z;
    float ax = accel->x, ay = accel->y, az = accel->z;

    // Rate of change of quaternion from gyro (rad/s) (1/2 * [q x w])
    float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    float qDot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    float qDot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    // Normalize the acceleration to find direction of gravity 
    // Check if gravity is valid to avoid spikes in gravity after landing
    float accel_norm = sqrtf(ax * ax + ay*ay + az*az);
    bool valid_gravity = (accel_norm > 0.8f && accel_norm < 1.2f);
    if (valid_gravity && accel_norm > 0.0f){
        float inv_acc = 1.0f / accel_norm;
        ax *= inv_acc, ay *= inv_acc, az *= inv_acc;
    } else {
        return;
    }
    
    // Helper variable to help with computing gradient descent drift correction
    float _2q0 = 2.0f * q0, _2q1 = 2.0f * q1, _2q2 = 2.0f * q2, _2q3 = 2.0f * q3;
    float _4q0 = 4.0f * q0, _4q1 = 4.0f * q1, _4q2 = 4.0f * q2;
    float _8q1 = 8.0f * q1, _8q2 = 8.0f * q2;
    float q0q0 = q0 * q0, q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;

    // Gradient descent correction ⁠⁠( error between measured gravity direction * transposed Jacobian 
    // that maps 3D vector error onto 4D quaternion direction [s0-s3] )
    float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    float s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    float s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
   
    float s_norm = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    if (s_norm > 0.0f) {
        float inv_s = 1.0f / s_norm;
        qDot1 -= f->beta * (s0 * inv_s);
        qDot2 -= f->beta * (s1 * inv_s);
        qDot3 -= f->beta * (s2 * inv_s);
        qDot4 -= f->beta * (s3 * inv_s);
        }   
    // Integrate and normalize
    f->q.w = q0 + qDot1 * dt;
    f->q.x = q1 + qDot2 * dt;
    f->q.y = q2 + qDot3 * dt;
    f->q.z = q3 + qDot4 * dt;
    f->q = quat_normalize(f->q);
}

// --- Public Header Implementation ---

ankle_tracker tracker_create(float beta) {
    
    if (!isfinite(beta) || beta <= 0.0f) return NULL;

    ankle_tracker tracker = calloc(1, sizeof(*tracker));
    if (!tracker) return NULL;

    tracker->shin_state.beta = beta;
    tracker->shin_state.q = (quat_t) {1.0f, 0.0f, 0.0f, 0.0f};

    tracker->foot_state.beta = beta;
    tracker->foot_state.q = (quat_t) {1.0f, 0.0f, 0.0f, 0.0f};

    tracker->offset_q = (quat_t) {1.0f, 0.0f, 0.0f, 0.0f};

    tracker->is_calibrated = false;
    return tracker;
}

void tracker_destroy(ankle_tracker tracker) {
    if (tracker == NULL) return;
    free(tracker);
}

bool tracker_calibrate(ankle_tracker tracker) {
    if (tracker == NULL) return false;

    quat_t q_shin_inv = quat_conjugate(tracker->shin_state.q);
    tracker->offset_q = quat_normalize(quat_multiply(q_shin_inv, tracker->foot_state.q));
    tracker->is_calibrated = true;
    tracker->first_sample = true;
    tracker->filtered_roll_vel = 0.0f;
    tracker->filtered_pitch_vel = 0.0f;

    return true;
}

void tracker_set_beta(ankle_tracker tracker, float beta){
    if (tracker == NULL || !isfinite(beta) || beta <= 0.0f) return;
    tracker->shin_state.beta = beta;
    tracker->foot_state.beta = beta;
}
bool tracker_update(ankle_tracker tracker, const imu_data_t *shin,
    const imu_data_t *foot, float dt, ankle_angles_t *out_angles) {

        // PRECONDITIONS
        if (tracker == NULL || shin == NULL || foot == NULL || out_angles == NULL) return false;
        if(!isfinite(dt) || dt <= 0.0f) return false;
        if (!imu_data_is_finite(shin) || !imu_data_is_finite(foot)) return false;

        madgwick_update(&tracker->shin_state, dt, &shin->gyro, &shin->accel);
        madgwick_update(&tracker->foot_state, dt, &foot->gyro, &foot->accel);

        // DEBUG invariant check (unit quaternion length)
        assert(fabs((tracker->shin_state.q.w * tracker->shin_state.q.w) + 
                     (tracker->shin_state.q.x * tracker->shin_state.q.x) + 
                     (tracker->shin_state.q.y * tracker->shin_state.q.y) + 
                     (tracker->shin_state.q.z * tracker->shin_state.q.z))-1.0f < 1e-3f);
        // Relative rotation and standing offset removal
        quat_t q_shin_inv = quat_conjugate(tracker->shin_state.q);
        quat_t q_rel = quat_multiply(q_shin_inv, tracker->foot_state.q);
        quat_t q_ankle = q_rel;
        if(tracker->is_calibrated){
            quat_t q_offset_inv = quat_conjugate(tracker->offset_q);
            q_ankle = quat_normalize(quat_multiply(q_offset_inv, q_rel));
        }

        // Convert to Euler angles (deg)
        float w = q_ankle.w, x = q_ankle.x, y = q_ankle.y, z = q_ankle.z;
        float roll = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * RAD_TO_DEG;
        float sinp = 2.0f * (w * y - z * x);
        float pitch = (fabsf(sinp) >= 1.0f) ? copysignf(90.0f, sinp) : (asinf(sinp) * RAD_TO_DEG);
        float yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * RAD_TO_DEG;

        out_angles->roll = roll;
        out_angles->pitch = pitch;
        out_angles->yaw = yaw;

        if (!tracker->is_calibrated) {
            out_angles->roll = 0.0f;
            out_angles->pitch = 0.0f;
            out_angles->threshold_reached = false;
        }
        
        if (tracker->first_sample){
            tracker->prev_roll = out_angles->roll;
            tracker->prev_pitch = out_angles->pitch;
            tracker->filtered_roll_vel = 0.0f;
            tracker->filtered_pitch_vel = 0.0f;
            tracker->first_sample = false; 
        } else {
            float raw_rvel= (out_angles->roll - tracker->prev_roll) / dt;
            float raw_pvel = (out_angles->pitch - tracker->prev_pitch) / dt;
            tracker->filtered_roll_vel = (VEL_EMA_ALPHA * raw_rvel) + ((1.0f-VEL_EMA_ALPHA) * tracker->filtered_roll_vel);
            tracker->filtered_roll_vel = (VEL_EMA_ALPHA * raw_rvel) + ((1.0f-VEL_EMA_ALPHA) * tracker->filtered_roll_vel);

            tracker->prev_roll = out_angles->roll;
            tracker->prev_pitch = out_angles->pitch;
        }
        out_angles->roll_vel = tracker->filtered_roll_vel;
        out_angles->pitch_vel = tracker->filtered_pitch_vel;

        // Evaluate combined angle + velocity threshold
        float abs_roll = fabsf(out_angles->roll);
        float abs_rvel = fabsf(out_angles->pitch);

        out_angles->threshold_reached = (abs_roll >= HARD_ROLL_THRESH_DEG) || 
        (abs_roll >= EARLY_ROLL_THRESH_DEG && abs_rvel >= ROLL_VEL_THRESH_DPS);
        
        return true;
    }
