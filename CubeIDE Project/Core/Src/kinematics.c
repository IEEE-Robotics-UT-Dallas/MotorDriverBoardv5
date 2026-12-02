/*
 * kinematics.c
 */

#include "kinematics.h"

#include <math.h>

#define PI_F 3.14159265f

float wrap_angle(float a)
{
    while (a > PI_F)   a -= 2.0f * PI_F;
    while (a <= -PI_F) a += 2.0f * PI_F;
    return a;
}

void mecanum_inverse(const MecanumGeometry *g, BodyVelocity v, float w[NUM_WHEELS])
{
    float inv_r = 1.0f / g->wheel_radius;
    float k = g->half_wheelbase + g->half_track;

    w[WHEEL_FL] = inv_r * (v.vx - v.vy - k * v.wz);
    w[WHEEL_FR] = inv_r * (v.vx + v.vy + k * v.wz);
    w[WHEEL_BL] = inv_r * (v.vx + v.vy - k * v.wz);
    w[WHEEL_BR] = inv_r * (v.vx - v.vy + k * v.wz);
}

BodyVelocity mecanum_forward(const MecanumGeometry *g, const float w[NUM_WHEELS])
{
    float r4 = g->wheel_radius * 0.25f;
    float k = g->half_wheelbase + g->half_track;
    BodyVelocity v;

    v.vx = r4 * ( w[WHEEL_FL] + w[WHEEL_FR] + w[WHEEL_BL] + w[WHEEL_BR]);
    v.vy = r4 * (-w[WHEEL_FL] + w[WHEEL_FR] + w[WHEEL_BL] - w[WHEEL_BR]);
    v.wz = r4 * (-w[WHEEL_FL] + w[WHEEL_FR] - w[WHEEL_BL] + w[WHEEL_BR]) / k;
    return v;
}

void wheel_speeds_saturate(float w[NUM_WHEELS], float max_rad_s)
{
    float peak = 0.0f;
    for (int i = 0; i < NUM_WHEELS; i++) {
        float a = fabsf(w[i]);
        if (a > peak) peak = a;
    }
    if (peak > max_rad_s) {
        float scale = max_rad_s / peak;
        for (int i = 0; i < NUM_WHEELS; i++) w[i] *= scale;
    }
}

void odometry_reset(Odometry *o)
{
    o->x = o->y = o->yaw = 0.0f;
    o->twist.vx = o->twist.vy = o->twist.wz = 0.0f;
    o->yaw_from_imu = false;
    o->last_imu_yaw = 0.0f;
    o->have_imu_yaw = false;
}

void odometry_update(Odometry *o, BodyVelocity body, bool imu_yaw_valid, float imu_yaw, float dt)
{
    if (imu_yaw_valid) {
        if (o->have_imu_yaw) {
            o->yaw = wrap_angle(o->yaw + wrap_angle(imu_yaw - o->last_imu_yaw));
        }
        o->last_imu_yaw = imu_yaw;
        o->have_imu_yaw = true;
        o->yaw_from_imu = true;
    } else {
        o->yaw = wrap_angle(o->yaw + body.wz * dt);
        o->have_imu_yaw = false;   /* re-anchor when the IMU comes back */
        o->yaw_from_imu = false;
    }

    float c = cosf(o->yaw);
    float s = sinf(o->yaw);
    o->x += (body.vx * c - body.vy * s) * dt;
    o->y += (body.vx * s + body.vy * c) * dt;
    o->twist = body;
}
