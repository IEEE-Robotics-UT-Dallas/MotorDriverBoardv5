/*
 * config.h
 *
 * Every tunable number for the drivetrain board in one place: robot
 * geometry, motor ratings, controller defaults, battery protection
 * thresholds, timeouts and publish rates.
 */

#ifndef INC_CONFIG_H_
#define INC_CONFIG_H_

/* ------------------------------------------------------------------------- */
/* Control loop                                                              */
/* ------------------------------------------------------------------------- */
#define CONTROL_PERIOD_MS           1
#define CONTROL_DT_S                0.001f

/* ------------------------------------------------------------------------- */
/* Mecanum geometry                                                          */
/* ------------------------------------------------------------------------- */
#define WHEEL_RADIUS_M              (0.065f * 0.5f)     /* 65 mm wheels                    */
#define HALF_WHEELBASE_M            (0.11975f * 0.5f)   /* front/rear axle spacing / 2     */
#define HALF_TRACK_M                (0.195f * 0.5f)     /* left/right wheel spacing / 2    */

#define ENCODER_PPR                 11.0f
#define GEAR_REDUCTION              30.0f
#define ENCODER_COUNTS_PER_REV      (4.0f * ENCODER_PPR * GEAR_REDUCTION)  /* x4 quadrature */
#define ENCODER_FILTER_ALPHA        0.2f                /* 1st-order IIR on wheel speed    */

/* ------------------------------------------------------------------------- */
/* Motors                                                                    */
/* ------------------------------------------------------------------------- */
/* All motor outputs are computed in volts and converted to duty cycle using
 * the measured battery voltage, so behaviour doesn't change as the pack
 * drains. Output is clamped to the motors' rated voltage. */
#define MOTOR_RATED_VOLTAGE_V       12.0f
#define MOTOR_NO_LOAD_SPEED_RAD_S   (330.0f * 0.10472f) /* 330 RPM at 12 V                 */

/* Wheel -> motor port mapping and direction. Left-side motors are mounted
 * mirrored, so their sign is flipped. Order: FL, FR, BL, BR. */
#define WHEEL_PORTS                 { 1, 0, 2, 3 }
#define WHEEL_SIGNS                 { -1.0f, 1.0f, -1.0f, 1.0f }

/* Accessory motors live on ports 4 and 5. Commands are -1..1 as a fraction
 * of MOTOR_RATED_VOLTAGE_V. */
#define ACCESSORY_PORT_BASE         4

/* ------------------------------------------------------------------------- */
/* Wheel velocity PID (output in VOLTS, input in wheel rad/s)                 */
/* ------------------------------------------------------------------------- */
/* Converted from the previous duty-cycle gains (kP 0.15, kF 0.022) at a
 * ~15.8 V pack. kF is the motor's speed constant: 12 V / no-load speed. */
#define PID_DEFAULT_KP              2.4f
#define PID_DEFAULT_KI              0.0f
#define PID_DEFAULT_KD              0.0f
#define PID_DEFAULT_KF              (MOTOR_RATED_VOLTAGE_V / MOTOR_NO_LOAD_SPEED_RAD_S)
#define PID_DEFAULT_I_LIMIT         1.0f                /* clamp on integral (rad)         */

/* ------------------------------------------------------------------------- */
/* Current limiting                                                          */
/* ------------------------------------------------------------------------- */
#define DRV_HW_CURRENT_LIMIT_A      7.0f                /* DRV chopping limit (DAC VREF)   */
#define ACC_HW_CURRENT_LIMIT_A      5.0f
#define SOFT_CURRENT_LIMITS_A       { 4.0f, 4.0f, 4.0f, 4.0f, 3.0f, 3.0f }

/* ------------------------------------------------------------------------- */
/* Battery protection (4S LiPo)                                              */
/* ------------------------------------------------------------------------- */
#define BATT_DIVIDER_RATIO          ((22.0f + 100.0f) / 22.0f)
#define BATT_FILTER_TAU_S           0.02f               /* LPF before all threshold checks */

/* Below this the pack is treated as absent (USB-only power, unplugged pack
 * or an open divider). Motors stay off; not a latched fault. */
#define BATT_PRESENT_MIN_V          6.0f
#define BATT_PRESENT_SETTLE_MS      250                 /* must read valid this long first */

#define BATT_LOW_WARN_V             14.0f               /* 3.50 V/cell: status flag only   */
#define BATT_UNDERVOLTAGE_V         13.2f               /* 3.30 V/cell sustained -> fault   */
#define BATT_UNDERVOLTAGE_MS        1000                /* tolerate sag under acceleration */
#define BATT_CRITICAL_V             12.0f               /* 3.00 V/cell -> fault quickly     */
#define BATT_CRITICAL_MS            50
#define BATT_OVERVOLTAGE_V          17.4f               /* 4.35 V/cell: wrong pack or bad reading */
#define BATT_OVERVOLTAGE_MS         50
#define BATT_CLEAR_MIN_V            14.0f               /* faults clear only above this     */

/* ------------------------------------------------------------------------- */
/* Watchdogs                                                                 */
/* ------------------------------------------------------------------------- */
#define CMD_VEL_TIMEOUT_MS          500                 /* stop wheels if cmd_vel goes quiet */
#define ADC_STALE_LIMIT_MS          5                   /* ADC sequence must complete      */
#define IMU_STALE_MS                100                 /* fall back to wheel yaw after    */
#define IMU_REINIT_MS               1000                /* reset the BNO085 after silence  */

/* ------------------------------------------------------------------------- */
/* IMU (BNO085) report intervals                                             */
/* ------------------------------------------------------------------------- */
#define IMU_ORIENTATION_PERIOD_US   10000               /* game rotation vector, 100 Hz    */
#define IMU_GYRO_PERIOD_US          10000
#define IMU_ACCEL_PERIOD_US         10000
#define IMU_MAG_PERIOD_US           20000               /* 50 Hz                           */

/* ------------------------------------------------------------------------- */
/* micro-ROS                                                                 */
/* ------------------------------------------------------------------------- */
/* The loop runs faster than the IMU so a sample is never skipped when a
 * reliable publish (which waits for the agent's ACK) delays an iteration.
 * IMU/mag are published whenever a new sample is waiting, at most once per
 * divider period. */
#define UROS_LOOP_PERIOD_MS         5
#define UROS_IMU_DIVIDER            1                   /* up to 200 Hz; follows the 100 Hz IMU */
#define UROS_ODOM_DIVIDER           4                   /*  50 Hz */
#define UROS_TELEMETRY_DIVIDER      4                   /*  50 Hz */
#define UROS_MAG_DIVIDER            8                   /*  25 Hz */
#define UROS_PING_PERIOD_MS         1000
#define UROS_TIME_SYNC_PERIOD_MS    10000

#define ODOM_FRAME_ID               "odom"
#define BASE_FRAME_ID               "base_link"
#define IMU_FRAME_ID                "imu_link"

#endif /* INC_CONFIG_H_ */
