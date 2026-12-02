/*
 * kinematics.h
 *
 * Mecanum drive kinematics and planar odometry. Pure C, no HAL.
 *
 * Wheel speeds are in rad/s, positive = the wheel rolls the robot forward
 * (motor mounting direction is handled elsewhere).
 */

#ifndef INC_KINEMATICS_H_
#define INC_KINEMATICS_H_

#include <stdbool.h>

typedef struct {
    float wheel_radius;   /* m                                    */
    float half_wheelbase; /* m, front/rear axle distance / 2      */
    float half_track;     /* m, left/right wheel distance / 2     */
} MecanumGeometry;

typedef struct {
    float vx;  /* m/s, forward    */
    float vy;  /* m/s, left       */
    float wz;  /* rad/s, CCW      */
} BodyVelocity;

enum { WHEEL_FL = 0, WHEEL_FR, WHEEL_BL, WHEEL_BR, NUM_WHEELS };

void mecanum_inverse(const MecanumGeometry *g, BodyVelocity v, float wheel_rad_s[NUM_WHEELS]);
BodyVelocity mecanum_forward(const MecanumGeometry *g, const float wheel_rad_s[NUM_WHEELS]);

/* Scale all wheel speeds down together if any exceeds max_rad_s, so the
 * robot keeps its commanded direction instead of curving. */
void wheel_speeds_saturate(float wheel_rad_s[NUM_WHEELS], float max_rad_s);

typedef struct {
    float x, y, yaw;          /* odom frame                         */
    BodyVelocity twist;       /* body frame                          */
    bool  yaw_from_imu;       /* last update used the IMU heading    */
    float last_imu_yaw;       /* internal: previous IMU yaw sample   */
    bool  have_imu_yaw;       /* internal                           */
} Odometry;

void odometry_reset(Odometry *o);

/* Integrate one step. If imu_yaw_valid, heading follows the IMU (by
 * applying its change since the last valid sample, so switching sources
 * never makes the heading jump); otherwise wheel odometry's wz is used. */
void odometry_update(Odometry *o, BodyVelocity body, bool imu_yaw_valid, float imu_yaw, float dt);

float wrap_angle(float a);

#endif /* INC_KINEMATICS_H_ */
