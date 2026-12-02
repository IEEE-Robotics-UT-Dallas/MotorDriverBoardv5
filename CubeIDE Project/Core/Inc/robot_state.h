/*
 * robot_state.h
 *
 * The one place tasks exchange data. Replaces the six one-slot message
 * queues: every item here is "latest value wins", so each is a plain struct
 * copied in or out under a very short critical section (a few hundred
 * bytes at most, well under a microsecond). Readers always get a
 * consistent snapshot; nobody blocks, and nothing is consumed by reading.
 *
 *   uROS task  --commands-->  control task   (state_*_cmd / state_get_commands)
 *   control    --telemetry->  uROS task      (state_set_telemetry / state_get_telemetry)
 *   IMU task   --samples--->  control, uROS  (state_set_imu_* / state_get_imu)
 */

#ifndef INC_ROBOT_STATE_H_
#define INC_ROBOT_STATE_H_

#include <stdbool.h>
#include <stdint.h>

#include "kinematics.h"
#include "pid.h"

#define NUM_DRIVE_MOTORS     4
#define NUM_ACCESSORY_MOTORS 2
#define NUM_MOTORS           (NUM_DRIVE_MOTORS + NUM_ACCESSORY_MOTORS)

/* ---- Commands (uROS -> control) ---------------------------------------- */

typedef struct {
    BodyVelocity drive;                       /* from /cmd_vel                   */
    uint32_t     drive_stamp_ms;              /* when it arrived (0 = never)      */
    float        accessory[NUM_ACCESSORY_MOTORS];  /* -1..1 of rated voltage     */
    PidGains     pid;
    uint32_t     clear_faults_seq;            /* bumps on every /clear_faults    */
} Commands;

void state_set_drive_cmd(BodyVelocity v);
void state_set_accessory_cmd(int index, float value);
void state_set_pid_gains(const PidGains *g);
void state_request_fault_clear(void);
void state_stop_all(void);                    /* zero drive + accessories         */
void state_get_commands(Commands *out);

/* ---- Control telemetry (control -> uROS) ------------------------------- */

typedef struct {
    uint32_t stamp_ms;
    float    battery_v;
    /* Per motor PORT (not wheel), matching the board's connector numbering. */
    float    wheel_speed[NUM_DRIVE_MOTORS];     /* rad/s, signed as the motor turns */
    float    wheel_setpoint[NUM_DRIVE_MOTORS];
    float    duty[NUM_MOTORS];                  /* -1..1 actually applied           */
    float    current[NUM_MOTORS];               /* A                                */
    uint32_t flags;                             /* FAULT_* | STATUS_*               */
    Odometry odom;
} Telemetry;

void state_set_telemetry(const Telemetry *t);
void state_get_telemetry(Telemetry *out);

/* ---- IMU (IMU task -> everyone) --------------------------------------- */

typedef struct {
    float    q[4];            /* orientation, w x y z (game rotation vector)   */
    float    gyro[3];         /* rad/s, calibrated                              */
    float    accel[3];        /* m/s^2, includes gravity                        */
    float    mag[3];          /* uT, calibrated                                 */
    uint32_t orientation_ms;  /* tick time each field was last updated (0=never) */
    uint32_t gyro_ms;
    uint32_t accel_ms;
    uint32_t mag_ms;
    uint8_t  orientation_accuracy;  /* sh2 status 0..3 */
    uint8_t  mag_accuracy;
} ImuData;

void state_set_imu_orientation(const float q_wxyz[4], uint8_t accuracy);
void state_set_imu_gyro(const float g[3]);
void state_set_imu_accel(const float a[3]);
void state_set_imu_mag(const float m[3], uint8_t accuracy);
void state_get_imu(ImuData *out);

/* Yaw (rad) from the latest orientation; false if older than max_age_ms. */
bool state_get_imu_yaw(float *yaw, uint32_t max_age_ms);

uint32_t state_now_ms(void);

#endif /* INC_ROBOT_STATE_H_ */
