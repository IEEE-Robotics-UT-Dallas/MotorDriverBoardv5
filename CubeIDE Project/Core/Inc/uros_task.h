/*
 * uros_task.h
 *
 *  Created on: Mar 13, 2026
 *      Author: John Ratke
 *
 * micro-ROS node "drivetrain_board".
 *
 * Publishes
 *   /odom        nav_msgs/Odometry          50 Hz, reliable
 *   /telemetry   std_msgs/Float32MultiArray 50 Hz, reliable (layout below)
 *   /imu/data    sensor_msgs/Imu           100 Hz, best effort (sensor QoS)
 *   /imu/mag     sensor_msgs/MagneticField  25 Hz, best effort (sensor QoS)
 *
 * Subscribes
 *   /cmd_vel            geometry_msgs/Twist   (stops after CMD_VEL_TIMEOUT_MS of silence)
 *   /accessory_motor_1  std_msgs/Float32      -1..1 of motor rated voltage
 *   /accessory_motor_2  std_msgs/Float32
 *   /pid_constants      std_msgs/Float32MultiArray [kP, kI, kD, kF, i_limit], volts per rad/s
 *   /clear_faults       std_msgs/Empty
 *
 * All motor commands are zeroed when the agent connection is lost.
 */

#ifndef __UROS_TASK_H__
#define __UROS_TASK_H__

#ifdef __cplusplus
extern "C" {
#endif

/* /telemetry layout. Indices 0-20 are unchanged from earlier firmware.
 * Motor values are by board port; speeds/setpoints are signed as the motor
 * turns (left-side wheels are mirrored). */
#define TELEM_IDX_BATTERY     0   /* V, filtered                        x1 */
#define TELEM_IDX_DUTY        1   /* -1..1 applied, ports 0-5           x6 */
#define TELEM_IDX_CURRENT     7   /* A, ports 0-5                       x6 */
#define TELEM_IDX_SPEED       13  /* rad/s, ports 0-3                   x4 */
#define TELEM_IDX_SETPOINT    17  /* rad/s, ports 0-3                   x4 */
#define TELEM_IDX_FLAGS       21  /* FAULT_* | STATUS_* bits (faults.h) x1 */
#define TELEMETRY_SIZE        22

void StartuROSTask(void *argument);

#ifdef __cplusplus
}
#endif

#endif
