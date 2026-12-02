# Drivetrain board firmware

STM32H562 + FreeRTOS + micro-ROS over USB CDC (`/dev/ttyACM*`).

```
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0
```

The board reconnects by itself if the agent restarts or the cable is pulled.
All motor commands are zeroed when the agent connection drops.

## Structure

| Task / module | Role |
|---|---|
| `control_task.c` | 1 kHz loop: encoders, battery check, wheel PID, current limit, PWM, odometry |
| `imu_task.c` + `BNO085.c` | BNO085 over SPI, woken by its INT line; re-initialises the sensor if it goes quiet |
| `uros_task.c` | micro-ROS node; converts ROS messages to and from `robot_state` |
| `usb_task.c` | TinyUSB device stack |
| `robot_state.c` | The only data shared between tasks: latest-value structs copied under a short critical section (replaces the old message queues) |
| `board.c` | All HAL access: PWM, encoders, ADC, DACs, driver sleep, nFAULT |
| `kinematics.c`, `pid.c`, `battery_guard.c` | Pure C, unit tested on the host (`make -C Tests`) |
| `config.h` | Every tunable: geometry, gains, thresholds, timeouts, rates |

## Topics

| Topic | Type | Rate / QoS |
|---|---|---|
| `/odom` | `nav_msgs/Odometry` | 50 Hz, reliable |
| `/telemetry` | `std_msgs/Float32MultiArray` | 50 Hz, reliable |
| `/imu/data` | `sensor_msgs/Imu` (game rotation vector, calibrated gyro, accel incl. gravity) | 100 Hz, best effort |
| `/imu/mag` | `sensor_msgs/MagneticField` (tesla) | 25 Hz, best effort |
| `/cmd_vel` | `geometry_msgs/Twist` | wheels stop after **500 ms** without a message |
| `/accessory_motor_1`, `_2` | `std_msgs/Float32` | -1..1 of the motor's rated 12 V |
| `/pid_constants` | `std_msgs/Float32MultiArray` | `[kP, kI, kD, kF, i_limit]`, **volts** per rad/s |
| `/clear_faults` | `std_msgs/Empty` | clears latched faults if the condition has gone |

Subscribers to the IMU topics must use sensor-data (best effort) QoS.
Timestamps are in the agent's clock (synced every 10 s).

### `/telemetry` layout

Indices 0-20 are unchanged from earlier firmware.

| Index | Content |
|---|---|
| 0 | battery voltage (filtered) |
| 1-6 | applied duty, ports 0-5 |
| 7-12 | motor current (A), ports 0-5 |
| 13-16 | wheel speed (rad/s), ports 0-3 |
| 17-20 | wheel speed setpoint (rad/s), ports 0-3 |
| 21 | fault/status bits (below) |

| Bit | Meaning |
|---|---|
| 0 | FAULT battery undervoltage (< 13.2 V for 1 s), latched |
| 1 | FAULT battery critical (< 12.0 V for 50 ms), latched |
| 2 | FAULT battery overvoltage (> 17.4 V for 50 ms), latched |
| 3 | FAULT ADC stopped updating, latched |
| 8 | motors enabled |
| 9 | battery absent (< 6 V, e.g. USB power only) |
| 10 | battery low (< 14.0 V), warning only |
| 11 | `cmd_vel` timed out |
| 12 / 13 | drive / accessory DRV nFAULT pin asserted |
| 14 | IMU data fresh |
| 15 | soft current limit active |

## Motor output and battery protection

The PID output is in **volts**. It is converted to duty with the measured pack
voltage (`duty = V / V_batt`), so the robot behaves the same on a full or a
tired pack. Outputs are clamped to the motors' rated 12 V; drive motors are
scaled together so the robot keeps its heading.

Motors are only enabled while `battery_guard` trusts the pack voltage:

- Below 6 V the pack counts as absent: motors off, no fault.
- Undervoltage, critical undervoltage and overvoltage latch a fault and shut
  the drivers off (nSLEEP low). Clear with `/clear_faults` once the pack reads
  at least 14.0 V, or swap the pack (unplugging it clears the latch).
- A broken divider reads ~0 V (absent) and a pegged ADC reads ~18 V
  (overvoltage), so a bad reading can never drive the motors.

Hardware current limits (DRV VREF via DAC) remain the backstop, with a
proportional soft limit per motor above it.
