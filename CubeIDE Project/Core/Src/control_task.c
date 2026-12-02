/*
 * control_task.c
 *
 * 1 kHz drivetrain loop:
 *   read sensors -> check safety -> wheel PID (volts) -> current limit
 *   -> battery compensation -> PWM -> odometry -> publish telemetry.
 *
 * Talks to the rest of the firmware only through robot_state.
 */

#include "control_task.h"

#include <math.h>

#include "FreeRTOS.h"
#include "task.h"

#include "battery_guard.h"
#include "board.h"
#include "config.h"
#include "faults.h"
#include "kinematics.h"
#include "pid.h"
#include "robot_state.h"

static const MecanumGeometry k_geometry = {
    .wheel_radius   = WHEEL_RADIUS_M,
    .half_wheelbase = HALF_WHEELBASE_M,
    .half_track     = HALF_TRACK_M,
};

static const int   k_wheel_port[NUM_WHEELS] = WHEEL_PORTS;
static const float k_wheel_sign[NUM_WHEELS] = WHEEL_SIGNS;
static const float k_soft_limit_a[NUM_MOTORS] = SOFT_CURRENT_LIMITS_A;

#define COUNTS_TO_RAD_S  (2.0f * 3.14159265f / (ENCODER_COUNTS_PER_REV * CONTROL_DT_S))

void StartControlTask(void *argument)
{
    (void)argument;

    board_init();

    BatteryGuard battery;
    battery_guard_init(&battery);

    PidState pid[NUM_WHEELS];
    for (int w = 0; w < NUM_WHEELS; w++) pid_reset(&pid[w]);

    Odometry odom;
    odometry_reset(&odom);

    float    motor_speed[NUM_DRIVE_MOTORS] = {0};   /* rad/s, by port, motor frame */
    uint32_t latched_faults = 0;                    /* non-battery latched faults   */
    uint32_t adc_dead_ms = 0;
    bool     outputs_on = false;

    Commands cmd;
    state_get_commands(&cmd);
    uint32_t handled_clear_seq = cmd.clear_faults_seq;

    Telemetry t = {0};
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
        uint32_t now = state_now_ms();
        state_get_commands(&cmd);

        /* ---- Sensors ---------------------------------------------------- */
        for (int p = 0; p < NUM_DRIVE_MOTORS; p++) {
            float raw = (float)board_encoder_delta(p) * COUNTS_TO_RAD_S;
            motor_speed[p] += ENCODER_FILTER_ALPHA * (raw - motor_speed[p]);
        }
        float wheel_speed[NUM_WHEELS];
        for (int w = 0; w < NUM_WHEELS; w++)
            wheel_speed[w] = k_wheel_sign[w] * motor_speed[k_wheel_port[w]];

        float current[NUM_MOTORS];
        for (int p = 0; p < NUM_MOTORS; p++) current[p] = board_motor_current(p);

        float v_raw = board_battery_voltage();
        battery_guard_update(&battery, v_raw, CONTROL_PERIOD_MS);

        if (board_adc_alive()) {
            adc_dead_ms = 0;
        } else if (++adc_dead_ms >= ADC_STALE_LIMIT_MS) {
            latched_faults |= FAULT_ADC_STALE;
        }

        /* ---- Faults ----------------------------------------------------- */
        if (cmd.clear_faults_seq != handled_clear_seq) {
            handled_clear_seq = cmd.clear_faults_seq;
            battery_guard_clear(&battery);
            if (adc_dead_ms == 0) latched_faults &= ~FAULT_ADC_STALE;
        }

        uint32_t flags = battery_guard_flags(&battery) | latched_faults;
        bool allowed = battery_guard_outputs_allowed(&battery)
                    && (latched_faults & FAULT_LATCHED_MASK) == 0;

        if (allowed != outputs_on) {
            board_set_drivers_enabled(allowed);
            outputs_on = allowed;
            for (int w = 0; w < NUM_WHEELS; w++) pid_reset(&pid[w]);
        }

        /* ---- Setpoints -------------------------------------------------- */
        bool cmd_fresh = cmd.drive_stamp_ms != 0
                      && (now - cmd.drive_stamp_ms) <= CMD_VEL_TIMEOUT_MS;
        BodyVelocity target = {0};
        if (cmd_fresh) target = cmd.drive;
        else           flags |= STATUS_CMD_VEL_TIMEOUT;

        float wheel_sp[NUM_WHEELS];
        mecanum_inverse(&k_geometry, target, wheel_sp);
        wheel_speeds_saturate(wheel_sp, MOTOR_NO_LOAD_SPEED_RAD_S);

        /* ---- Control (volts, by port) ----------------------------------- */
        float volts[NUM_MOTORS] = {0};
        if (outputs_on) {
            float peak = 0.0f;
            for (int w = 0; w < NUM_WHEELS; w++) {
                float v = pid_update(&pid[w], &cmd.pid, wheel_sp[w], wheel_speed[w], CONTROL_DT_S);
                volts[k_wheel_port[w]] = k_wheel_sign[w] * v;
                if (fabsf(v) > peak) peak = fabsf(v);
            }
            /* Keep drive motors within their rating, scaling together so the
             * robot holds its direction. */
            if (peak > MOTOR_RATED_VOLTAGE_V) {
                float s = MOTOR_RATED_VOLTAGE_V / peak;
                for (int p = 0; p < NUM_DRIVE_MOTORS; p++) volts[p] *= s;
            }
            for (int i = 0; i < NUM_ACCESSORY_MOTORS; i++)
                volts[ACCESSORY_PORT_BASE + i] = cmd.accessory[i] * MOTOR_RATED_VOLTAGE_V;

            /* Soft current limit: back off proportionally above the limit.
             * (The DRV's own chopping limit is the hard backstop.) */
            for (int p = 0; p < NUM_MOTORS; p++) {
                if (current[p] > k_soft_limit_a[p]) {
                    volts[p] *= k_soft_limit_a[p] / current[p];
                    flags |= STATUS_CURRENT_LIMITING;
                }
            }
        }

        /* ---- Output ----------------------------------------------------- */
        /* outputs_on guarantees a present, in-range battery reading. */
        float duty[NUM_MOTORS];
        for (int p = 0; p < NUM_MOTORS; p++) {
            duty[p] = outputs_on ? volts[p] / battery.v_filtered : 0.0f;
            if (duty[p] > 1.0f) duty[p] = 1.0f;
            if (duty[p] < -1.0f) duty[p] = -1.0f;
            board_set_duty(p, duty[p]);
        }

        if (outputs_on)               flags |= STATUS_MOTORS_ENABLED;
        if (board_drive_nfault())     flags |= STATUS_DRV_NFAULT;
        if (board_accessory_nfault()) flags |= STATUS_ACC_NFAULT;

        /* ---- Odometry --------------------------------------------------- */
        float imu_yaw = 0.0f;
        bool imu_ok = state_get_imu_yaw(&imu_yaw, IMU_STALE_MS);
        if (imu_ok) flags |= STATUS_IMU_OK;
        odometry_update(&odom, mecanum_forward(&k_geometry, wheel_speed), imu_ok, imu_yaw, CONTROL_DT_S);

        /* ---- Telemetry -------------------------------------------------- */
        t.stamp_ms  = now;
        t.battery_v = battery.v_filtered;
        for (int p = 0; p < NUM_DRIVE_MOTORS; p++) t.wheel_speed[p] = motor_speed[p];
        for (int w = 0; w < NUM_WHEELS; w++)
            t.wheel_setpoint[k_wheel_port[w]] = k_wheel_sign[w] * wheel_sp[w];
        for (int p = 0; p < NUM_MOTORS; p++) {
            t.duty[p] = duty[p];
            t.current[p] = current[p];
        }
        t.flags = flags;
        t.odom = odom;
        state_set_telemetry(&t);
    }
}
