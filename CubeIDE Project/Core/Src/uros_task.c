/*
 * uros_task.c
 *
 *  Created on: Mar 13, 2026
 *      Author: John Ratke
 *
 * micro-ROS bridge. Converts between ROS messages and robot_state; owns all
 * rcl objects. Runs the standard reconnect state machine so the board
 * recovers by itself when the agent restarts or USB is unplugged.
 */

#include "uros_task.h"

#include <math.h>
#include <string.h>

#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string_functions.h>
#include <uxr/client/transport.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/magnetic_field.h>
#include <std_msgs/msg/empty.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/float32_multi_array.h>

#include "config.h"
#include "robot_state.h"

/* Transport (usb_cdc_transport.c) and allocators (microros_allocators.c). */
bool   cubemx_transport_open(struct uxrCustomTransport *transport);
bool   cubemx_transport_close(struct uxrCustomTransport *transport);
size_t cubemx_transport_write(struct uxrCustomTransport *transport, const uint8_t *buf, size_t len, uint8_t *err);
size_t cubemx_transport_read(struct uxrCustomTransport *transport, uint8_t *buf, size_t len, int timeout, uint8_t *err);
void  *microros_allocate(size_t size, void *state);
void   microros_deallocate(void *pointer, void *state);
void  *microros_reallocate(void *pointer, size_t size, void *state);
void  *microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void *state);

/* Rough BNO085 noise figures (variance, diagonal), see the datasheet. */
#define IMU_ORIENTATION_VAR  1.2e-3   /* ~2 deg  */
#define IMU_GYRO_VAR         2.5e-5   /* ~0.005 rad/s */
#define IMU_ACCEL_VAR        2.5e-3   /* ~0.05 m/s^2  */

/* GCC ignores (void) casts on warn_unused_result functions. */
#define IGNORE_RET(x) do { rcl_ret_t ignored_ = (x); (void)ignored_; } while (0)

/* ---- rcl objects (live only while connected) ---------------------------- */
static rcl_allocator_t s_allocator;
static rclc_support_t  s_support;
static rcl_node_t      s_node;
static rclc_executor_t s_executor;

static rcl_publisher_t s_odom_pub, s_telem_pub, s_imu_pub, s_mag_pub;
static rcl_subscription_t s_twist_sub, s_acc_sub[NUM_ACCESSORY_MOTORS], s_pid_sub, s_clear_sub;

/* ---- Messages (allocated once, reused) ---------------------------------- */
static nav_msgs__msg__Odometry              s_odom_msg;
static sensor_msgs__msg__Imu                s_imu_msg;
static sensor_msgs__msg__MagneticField      s_mag_msg;
static std_msgs__msg__Float32MultiArray     s_telem_msg;
static float                                s_telem_buf[TELEMETRY_SIZE];
static std_msgs__msg__MultiArrayDimension   s_telem_dim;

static geometry_msgs__msg__Twist            s_twist_in;
static std_msgs__msg__Float32               s_acc_in[NUM_ACCESSORY_MOTORS];
static std_msgs__msg__Float32MultiArray     s_pid_in;
static float                                s_pid_in_buf[5];
static std_msgs__msg__Empty                 s_clear_in;

/* ---- Subscription callbacks -------------------------------------------- */

static void on_cmd_vel(const void *msgin)
{
    const geometry_msgs__msg__Twist *m = msgin;
    BodyVelocity v = { (float)m->linear.x, (float)m->linear.y, (float)m->angular.z };
    if (isfinite(v.vx) && isfinite(v.vy) && isfinite(v.wz)) state_set_drive_cmd(v);
}

static void on_accessory_1(const void *msgin) { state_set_accessory_cmd(0, ((const std_msgs__msg__Float32 *)msgin)->data); }
static void on_accessory_2(const void *msgin) { state_set_accessory_cmd(1, ((const std_msgs__msg__Float32 *)msgin)->data); }

static void on_pid_constants(const void *msgin)
{
    const std_msgs__msg__Float32MultiArray *m = msgin;
    if (m->data.size != 5) return;
    for (size_t i = 0; i < 5; i++) if (!isfinite(m->data.data[i])) return;
    PidGains g = { m->data.data[0], m->data.data[1], m->data.data[2], m->data.data[3], m->data.data[4] };
    state_set_pid_gains(&g);
}

static void on_clear_faults(const void *msgin)
{
    (void)msgin;
    state_request_fault_clear();
}

/* ---- Time ------------------------------------------------------------- */

/* ROS time for a sample taken at sample_ms (FreeRTOS ticks). Uses the
 * agent's clock once synchronised, else time since boot. */
static void stamp_from_ms(builtin_interfaces__msg__Time *stamp, uint32_t sample_ms)
{
    int64_t ns;
    if (rmw_uros_epoch_synchronized()) {
        ns = rmw_uros_epoch_nanos() - (int64_t)(state_now_ms() - sample_ms) * 1000000LL;
    } else {
        ns = (int64_t)sample_ms * 1000000LL;
    }
    stamp->sec = (int32_t)(ns / 1000000000LL);
    stamp->nanosec = (uint32_t)(ns % 1000000000LL);
}

/* ---- Publishing -------------------------------------------------------- */

static void publish_odom(const Telemetry *t)
{
    const Odometry *o = &t->odom;
    stamp_from_ms(&s_odom_msg.header.stamp, t->stamp_ms);
    s_odom_msg.pose.pose.position.x = o->x;
    s_odom_msg.pose.pose.position.y = o->y;
    s_odom_msg.pose.pose.orientation.z = sinf(o->yaw * 0.5f);
    s_odom_msg.pose.pose.orientation.w = cosf(o->yaw * 0.5f);
    s_odom_msg.twist.twist.linear.x = o->twist.vx;
    s_odom_msg.twist.twist.linear.y = o->twist.vy;
    s_odom_msg.twist.twist.angular.z = o->twist.wz;
    IGNORE_RET(rcl_publish(&s_odom_pub, &s_odom_msg, NULL));
}

static void publish_telemetry(const Telemetry *t)
{
    float *d = s_telem_buf;
    d[TELEM_IDX_BATTERY] = t->battery_v;
    for (int p = 0; p < NUM_MOTORS; p++) {
        d[TELEM_IDX_DUTY + p] = t->duty[p];
        d[TELEM_IDX_CURRENT + p] = t->current[p];
    }
    for (int p = 0; p < NUM_DRIVE_MOTORS; p++) {
        d[TELEM_IDX_SPEED + p] = t->wheel_speed[p];
        d[TELEM_IDX_SETPOINT + p] = t->wheel_setpoint[p];
    }
    d[TELEM_IDX_FLAGS] = (float)t->flags;   /* exact: bits fit in a float mantissa */
    IGNORE_RET(rcl_publish(&s_telem_pub, &s_telem_msg, NULL));
}

static void publish_imu(const ImuData *imu)
{
    stamp_from_ms(&s_imu_msg.header.stamp, imu->gyro_ms);
    s_imu_msg.orientation.w = imu->q[0];
    s_imu_msg.orientation.x = imu->q[1];
    s_imu_msg.orientation.y = imu->q[2];
    s_imu_msg.orientation.z = imu->q[3];
    /* REP-145: -1 in [0] means "no orientation estimate". */
    s_imu_msg.orientation_covariance[0] = imu->orientation_ms ? IMU_ORIENTATION_VAR : -1.0;
    s_imu_msg.angular_velocity.x = imu->gyro[0];
    s_imu_msg.angular_velocity.y = imu->gyro[1];
    s_imu_msg.angular_velocity.z = imu->gyro[2];
    s_imu_msg.linear_acceleration.x = imu->accel[0];
    s_imu_msg.linear_acceleration.y = imu->accel[1];
    s_imu_msg.linear_acceleration.z = imu->accel[2];
    IGNORE_RET(rcl_publish(&s_imu_pub, &s_imu_msg, NULL));
}

static void publish_mag(const ImuData *imu)
{
    stamp_from_ms(&s_mag_msg.header.stamp, imu->mag_ms);
    s_mag_msg.magnetic_field.x = imu->mag[0] * 1e-6;   /* uT -> T */
    s_mag_msg.magnetic_field.y = imu->mag[1] * 1e-6;
    s_mag_msg.magnetic_field.z = imu->mag[2] * 1e-6;
    IGNORE_RET(rcl_publish(&s_mag_pub, &s_mag_msg, NULL));
}

/* ---- Message setup (once) --------------------------------------------- */

static void init_messages(void)
{
    nav_msgs__msg__Odometry__init(&s_odom_msg);
    rosidl_runtime_c__String__assign(&s_odom_msg.header.frame_id, ODOM_FRAME_ID);
    rosidl_runtime_c__String__assign(&s_odom_msg.child_frame_id, BASE_FRAME_ID);

    sensor_msgs__msg__Imu__init(&s_imu_msg);
    rosidl_runtime_c__String__assign(&s_imu_msg.header.frame_id, IMU_FRAME_ID);
    for (int i = 0; i < 3; i++) {
        s_imu_msg.orientation_covariance[i * 4] = IMU_ORIENTATION_VAR;
        s_imu_msg.angular_velocity_covariance[i * 4] = IMU_GYRO_VAR;
        s_imu_msg.linear_acceleration_covariance[i * 4] = IMU_ACCEL_VAR;
    }

    sensor_msgs__msg__MagneticField__init(&s_mag_msg);
    rosidl_runtime_c__String__assign(&s_mag_msg.header.frame_id, IMU_FRAME_ID);

    std_msgs__msg__Float32MultiArray__init(&s_telem_msg);
    rosidl_runtime_c__String__assign(&s_telem_dim.label, "");
    s_telem_dim.size = TELEMETRY_SIZE;
    s_telem_dim.stride = TELEMETRY_SIZE;
    s_telem_msg.layout.dim.data = &s_telem_dim;
    s_telem_msg.layout.dim.size = 1;
    s_telem_msg.layout.dim.capacity = 1;
    s_telem_msg.data.data = s_telem_buf;
    s_telem_msg.data.size = TELEMETRY_SIZE;
    s_telem_msg.data.capacity = TELEMETRY_SIZE;

    s_pid_in.data.data = s_pid_in_buf;
    s_pid_in.data.capacity = 5;
    s_pid_in.data.size = 0;
}

/* ---- Entity lifecycle -------------------------------------------------- */

#define CHECK(x) do { if ((x) != RCL_RET_OK) return false; } while (0)

static void zero_entities(void)
{
    memset(&s_support, 0, sizeof s_support);
    s_node = rcl_get_zero_initialized_node();
    s_executor = rclc_executor_get_zero_initialized_executor();
    s_odom_pub = s_telem_pub = s_imu_pub = s_mag_pub = rcl_get_zero_initialized_publisher();
    s_twist_sub = s_pid_sub = s_clear_sub = rcl_get_zero_initialized_subscription();
    for (int i = 0; i < NUM_ACCESSORY_MOTORS; i++) s_acc_sub[i] = rcl_get_zero_initialized_subscription();
}

static bool create_entities(void)
{
    zero_entities();
    s_allocator = rcl_get_default_allocator();
    CHECK(rclc_support_init(&s_support, 0, NULL, &s_allocator));
    CHECK(rclc_node_init_default(&s_node, "drivetrain_board", "", &s_support));

    CHECK(rclc_publisher_init_default(&s_odom_pub, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));
    CHECK(rclc_publisher_init_default(&s_telem_pub, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "telemetry"));
    /* Reliable publishers normally block until the agent ACKs each message
     * (5-40 ms over USB), which starves the IMU stream. With a 0 ms session
     * timeout the reliable XRCE stream still retransmits until acknowledged,
     * but rcl_publish() returns immediately; ACKs are handled on the next spin. */
    CHECK(rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&s_odom_pub), 0));
    CHECK(rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&s_telem_pub), 0));

    CHECK(rclc_publisher_init_best_effort(&s_imu_pub, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data"));
    CHECK(rclc_publisher_init_best_effort(&s_mag_pub, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, MagneticField), "imu/mag"));

    CHECK(rclc_subscription_init_default(&s_twist_sub, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
    CHECK(rclc_subscription_init_default(&s_acc_sub[0], &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "accessory_motor_1"));
    CHECK(rclc_subscription_init_default(&s_acc_sub[1], &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "accessory_motor_2"));
    CHECK(rclc_subscription_init_default(&s_pid_sub, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "pid_constants"));
    CHECK(rclc_subscription_init_default(&s_clear_sub, &s_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Empty), "clear_faults"));

    CHECK(rclc_executor_init(&s_executor, &s_support.context, 5, &s_allocator));
    CHECK(rclc_executor_add_subscription(&s_executor, &s_twist_sub, &s_twist_in, on_cmd_vel, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&s_executor, &s_acc_sub[0], &s_acc_in[0], on_accessory_1, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&s_executor, &s_acc_sub[1], &s_acc_in[1], on_accessory_2, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&s_executor, &s_pid_sub, &s_pid_in, on_pid_constants, ON_NEW_DATA));
    CHECK(rclc_executor_add_subscription(&s_executor, &s_clear_sub, &s_clear_in, on_clear_faults, ON_NEW_DATA));

    rmw_uros_sync_session(100);
    return true;
}

static void destroy_entities(void)
{
    /* The agent is gone: don't wait for it to acknowledge each deletion. */
    rmw_context_t *rmw_ctx = rcl_context_get_rmw_context(&s_support.context);
    if (rmw_ctx) (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_ctx, 0);

    IGNORE_RET(rclc_executor_fini(&s_executor));
    IGNORE_RET(rcl_subscription_fini(&s_clear_sub, &s_node));
    IGNORE_RET(rcl_subscription_fini(&s_pid_sub, &s_node));
    IGNORE_RET(rcl_subscription_fini(&s_acc_sub[1], &s_node));
    IGNORE_RET(rcl_subscription_fini(&s_acc_sub[0], &s_node));
    IGNORE_RET(rcl_subscription_fini(&s_twist_sub, &s_node));
    IGNORE_RET(rcl_publisher_fini(&s_mag_pub, &s_node));
    IGNORE_RET(rcl_publisher_fini(&s_imu_pub, &s_node));
    IGNORE_RET(rcl_publisher_fini(&s_telem_pub, &s_node));
    IGNORE_RET(rcl_publisher_fini(&s_odom_pub, &s_node));
    IGNORE_RET(rcl_node_fini(&s_node));
    IGNORE_RET(rclc_support_fini(&s_support));
}

/* ---- Task -------------------------------------------------------------- */

typedef enum { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED } AgentState;

void StartuROSTask(void *argument)
{
    (void)argument;

    rmw_uros_set_custom_transport(true, NULL,
        cubemx_transport_open, cubemx_transport_close,
        cubemx_transport_write, cubemx_transport_read);

    rcl_allocator_t freertos_allocator = rcutils_get_zero_initialized_allocator();
    freertos_allocator.allocate      = microros_allocate;
    freertos_allocator.deallocate    = microros_deallocate;
    freertos_allocator.reallocate    = microros_reallocate;
    freertos_allocator.zero_allocate = microros_zero_allocate;
    if (!rcutils_set_default_allocator(&freertos_allocator)) Error_Handler();

    init_messages();

    AgentState state = WAITING_AGENT;
    uint32_t   cycle = 0;
    uint32_t   last_ping_ms = 0, last_sync_ms = 0;
    uint32_t   last_imu_ms = 0, last_mag_ms = 0;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(UROS_LOOP_PERIOD_MS));
        uint32_t now = state_now_ms();

        switch (state) {
        case WAITING_AGENT:
            if ((now - last_ping_ms) >= 500) {
                last_ping_ms = now;
                if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) state = AGENT_AVAILABLE;
            }
            break;

        case AGENT_AVAILABLE:
            if (create_entities()) {
                state = AGENT_CONNECTED;
                last_ping_ms = last_sync_ms = now;
            } else {
                destroy_entities();
                state = WAITING_AGENT;
            }
            break;

        case AGENT_CONNECTED: {
            if ((now - last_ping_ms) >= UROS_PING_PERIOD_MS) {
                last_ping_ms = now;
                if (rmw_uros_ping_agent(50, 3) != RMW_RET_OK) {
                    state = AGENT_DISCONNECTED;
                    break;
                }
            }
            if ((now - last_sync_ms) >= UROS_TIME_SYNC_PERIOD_MS) {
                last_sync_ms = now;
                rmw_uros_sync_session(50);
            }

            IGNORE_RET(rclc_executor_spin_some(&s_executor, RCL_MS_TO_NS(1)));

            cycle++;
            Telemetry t;
            ImuData imu;
            if (cycle % UROS_ODOM_DIVIDER == 0 || cycle % UROS_TELEMETRY_DIVIDER == 0)
                state_get_telemetry(&t);
            if (cycle % UROS_ODOM_DIVIDER == 0)      publish_odom(&t);
            if (cycle % UROS_TELEMETRY_DIVIDER == 0) publish_telemetry(&t);

            state_get_imu(&imu);
            if (cycle % UROS_IMU_DIVIDER == 0 && imu.gyro_ms != last_imu_ms) {
                last_imu_ms = imu.gyro_ms;
                publish_imu(&imu);
            }
            if (cycle % UROS_MAG_DIVIDER == 0 && imu.mag_ms != last_mag_ms) {
                last_mag_ms = imu.mag_ms;
                publish_mag(&imu);
            }
            break;
        }

        case AGENT_DISCONNECTED:
            state_stop_all();
            destroy_entities();
            state = WAITING_AGENT;
            break;
        }
    }
}
