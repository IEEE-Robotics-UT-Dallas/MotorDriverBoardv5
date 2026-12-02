/*
 * robot_state.c
 */

#include "robot_state.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "config.h"

static Commands  s_cmd = {
    .pid = { PID_DEFAULT_KP, PID_DEFAULT_KI, PID_DEFAULT_KD, PID_DEFAULT_KF, PID_DEFAULT_I_LIMIT },
};
static Telemetry s_telem;
static ImuData   s_imu;

#define LOCKED(stmt) do { taskENTER_CRITICAL(); stmt; taskEXIT_CRITICAL(); } while (0)

uint32_t state_now_ms(void)
{
    /* configTICK_RATE_HZ is 1000. */
    uint32_t t = (uint32_t)xTaskGetTickCount();
    return t ? t : 1;   /* 0 means "never" in stamps */
}

/* ---- Commands ---------------------------------------------------------- */

void state_set_drive_cmd(BodyVelocity v)
{
    uint32_t now = state_now_ms();
    LOCKED(s_cmd.drive = v; s_cmd.drive_stamp_ms = now);
}

void state_set_accessory_cmd(int index, float value)
{
    if (index < 0 || index >= NUM_ACCESSORY_MOTORS || !isfinite(value)) return;
    if (value > 1.0f) value = 1.0f;
    if (value < -1.0f) value = -1.0f;
    LOCKED(s_cmd.accessory[index] = value);
}

void state_set_pid_gains(const PidGains *g)
{
    LOCKED(s_cmd.pid = *g);
}

void state_request_fault_clear(void)
{
    LOCKED(s_cmd.clear_faults_seq++);
}

void state_stop_all(void)
{
    LOCKED(
        s_cmd.drive.vx = s_cmd.drive.vy = s_cmd.drive.wz = 0.0f;
        s_cmd.drive_stamp_ms = 0;
        for (int i = 0; i < NUM_ACCESSORY_MOTORS; i++) s_cmd.accessory[i] = 0.0f
    );
}

void state_get_commands(Commands *out)
{
    LOCKED(*out = s_cmd);
}

/* ---- Telemetry --------------------------------------------------------- */

void state_set_telemetry(const Telemetry *t)
{
    LOCKED(s_telem = *t);
}

void state_get_telemetry(Telemetry *out)
{
    LOCKED(*out = s_telem);
}

/* ---- IMU --------------------------------------------------------------- */

void state_set_imu_orientation(const float q[4], uint8_t accuracy)
{
    uint32_t now = state_now_ms();
    LOCKED(memcpy(s_imu.q, q, sizeof s_imu.q);
           s_imu.orientation_accuracy = accuracy;
           s_imu.orientation_ms = now);
}

void state_set_imu_gyro(const float g[3])
{
    uint32_t now = state_now_ms();
    LOCKED(memcpy(s_imu.gyro, g, sizeof s_imu.gyro); s_imu.gyro_ms = now);
}

void state_set_imu_accel(const float a[3])
{
    uint32_t now = state_now_ms();
    LOCKED(memcpy(s_imu.accel, a, sizeof s_imu.accel); s_imu.accel_ms = now);
}

void state_set_imu_mag(const float m[3], uint8_t accuracy)
{
    uint32_t now = state_now_ms();
    LOCKED(memcpy(s_imu.mag, m, sizeof s_imu.mag);
           s_imu.mag_accuracy = accuracy;
           s_imu.mag_ms = now);
}

void state_get_imu(ImuData *out)
{
    LOCKED(*out = s_imu);
}

bool state_get_imu_yaw(float *yaw, uint32_t max_age_ms)
{
    float q[4];
    uint32_t stamp;
    LOCKED(memcpy(q, s_imu.q, sizeof q); stamp = s_imu.orientation_ms);

    if (stamp == 0 || (state_now_ms() - stamp) > max_age_ms) return false;

    float w = q[0], x = q[1], y = q[2], z = q[3];
    *yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
    return true;
}
