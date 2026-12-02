/*
 * uros_task.c
 *
 *  Created on: Mar 13, 2026
 *      Author: John Ratke
 */

#include "uros_task.h"
#include "shared_resources.h"

#include "stm32h5xx_hal.h"
#include "main.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/publisher.h>
#include <rclc/executor.h>
#include <uxr/client/transport.h>
#include <rmw_microxrcedds_c/config.h>
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string_functions.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/float32.h>

bool cubemx_transport_open(struct uxrCustomTransport * transport);
bool cubemx_transport_close(struct uxrCustomTransport * transport);
size_t cubemx_transport_write(struct uxrCustomTransport* transport, const uint8_t * buf, size_t len, uint8_t * err);
size_t cubemx_transport_read(struct uxrCustomTransport* transport, uint8_t* buf, size_t len, int timeout, uint8_t* err);

void * microros_allocate(size_t size, void * state);
void microros_deallocate(void * pointer, void * state);
void * microros_reallocate(void * pointer, size_t size, void * state);
void * microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void * state);

extern osMessageQueueId_t odomQueueHandle;
extern osMessageQueueId_t twistQueueHandle;
extern osMessageQueueId_t pidQueueHandle;
extern osMessageQueueId_t telemetryQueueHandle;
extern osMessageQueueId_t acc1QueueHandle;
extern osMessageQueueId_t acc2QueueHandle;

rcl_timer_t odom_timer;
rcl_publisher_t odom_pub;

rcl_timer_t telemetry_timer;
rcl_publisher_t telemetry_pub;

rcl_subscription_t twist_sub;

rcl_subscription_t acc1_sub;
rcl_subscription_t acc2_sub;

rcl_subscription_t pid_sub;

void twist_sub_callback(const void * msgin)
{
    const geometry_msgs__msg__Twist * msg =
        (const geometry_msgs__msg__Twist *)msgin;

	osMessageQueueReset(twistQueueHandle);
	osMessageQueuePut(twistQueueHandle, msg, 0, 0);
}

void acc1_sub_callback(const void * msgin)
{
    const std_msgs__msg__Float32 * msg =
        (const std_msgs__msg__Float32 *)msgin;

	osMessageQueueReset(acc1QueueHandle);
	osMessageQueuePut(acc1QueueHandle, &msg->data, 0, 0);
}

void acc2_sub_callback(const void * msgin)
{
    const std_msgs__msg__Float32 * msg =
        (const std_msgs__msg__Float32 *)msgin;

	osMessageQueueReset(acc2QueueHandle);
	osMessageQueuePut(acc2QueueHandle, &msg->data, 0, 0);
}

void pid_sub_callback(const void * msgin)
{
    const std_msgs__msg__Float32MultiArray * msg =
        (const std_msgs__msg__Float32MultiArray *)msgin;

    if (msg == NULL || msg->data.size != 5) return;

	osMessageQueueReset(pidQueueHandle);
	osMessageQueuePut(pidQueueHandle, msg->data.data, 0, 0);
}

void odom_timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{
	(void) timer;
	(void) last_call_time;

	nav_msgs__msg__Odometry msg;
	osStatus_t status = osMessageQueueGet(odomQueueHandle, &msg, NULL, 0);

	if (status == osOK) {
		rcl_publish(&odom_pub, &msg, NULL);
	}
}

void telemetry_timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{
	(void) timer;
	(void) last_call_time;

	static float telemetry_data[TELEMETRY_SIZE];
	osStatus_t status = osMessageQueueGet(telemetryQueueHandle, &telemetry_data, NULL, 0);

	if (status == osOK) {
		std_msgs__msg__Float32MultiArray msg = {0};

	    static std_msgs__msg__MultiArrayDimension dim[1] = {0};
	    dim[0].size     = TELEMETRY_SIZE;
	    dim[0].stride   = TELEMETRY_SIZE;
	    rosidl_runtime_c__String__assign(&dim[0].label, "");

	    msg.layout.dim.data     = dim;
	    msg.layout.dim.size     = 1;
	    msg.layout.dim.capacity = 1;
	    msg.layout.data_offset   = 0;

	    msg.data.data     = telemetry_data;
	    msg.data.size     = TELEMETRY_SIZE;
	    msg.data.capacity = TELEMETRY_SIZE;

	    rcl_publish(&telemetry_pub, &msg, NULL);
	}
}

void StartuROSTask(void *argument) {
	rmw_uros_set_custom_transport(
		true,
		NULL, /* USB CDC transport needs no args */
		cubemx_transport_open,
		cubemx_transport_close,
		cubemx_transport_write,
		cubemx_transport_read
	);

    /* Over USB the board boots long before the host opens the port and starts
     * the agent; rclc_support_init() fails (and the code below crashes on the
     * half-initialised support struct) unless we wait for the agent first. */
    while (rmw_uros_ping_agent(100, 10) != RMW_RET_OK) {
        osDelay(100);
    }

	rcl_allocator_t freeRTOS_allocator = rcutils_get_zero_initialized_allocator();
	freeRTOS_allocator.allocate = microros_allocate;
	freeRTOS_allocator.deallocate = microros_deallocate;
	freeRTOS_allocator.reallocate = microros_reallocate;
	freeRTOS_allocator.zero_allocate =  microros_zero_allocate;

	if (!rcutils_set_default_allocator(&freeRTOS_allocator)) {
    	Error_Handler();
	}

	rclc_executor_t executor;
	rclc_support_t support;
	rcl_allocator_t allocator;
	rcl_node_t node;

	allocator = rcl_get_default_allocator();

	rclc_support_init(&support, 0, NULL, &allocator);

	rclc_node_init_default(&node, "drivetrain_board", "", &support);

	rclc_publisher_init_default(
		&odom_pub,
		&node,
		ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
		"odom"
	);

	rclc_timer_init_default2(
      &odom_timer,
      &support,
      RCL_MS_TO_NS(100),
      odom_timer_callback,
	  true
   );

	rclc_publisher_init_default(
		&telemetry_pub,
		&node,
		ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
		"telemetry"
	);

	rclc_timer_init_default2(
      &telemetry_timer,
      &support,
      RCL_MS_TO_NS(20),
      telemetry_timer_callback,
	  true
   );

	rclc_subscription_init_default(
		&twist_sub,
		&node,
		ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
		"cmd_vel"
	);

	rclc_subscription_init_default(
		&acc1_sub,
		&node,
		ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
		"accessory_motor_1"
	);

	rclc_subscription_init_default(
		&acc2_sub,
		&node,
		ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
		"accessory_motor_2"
	);

	rclc_subscription_init_default(
		&pid_sub,
		&node,
		ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
		"pid_constants"
	);

	rclc_executor_init(&executor, &support.context, 6, &allocator);
	rclc_executor_add_timer(&executor, &odom_timer);
	rclc_executor_add_timer(&executor, &telemetry_timer);
	static geometry_msgs__msg__Twist twist_msg;
	rclc_executor_add_subscription(
		&executor,
		&twist_sub,
		&twist_msg,
		&twist_sub_callback,
		ON_NEW_DATA
	);

	static std_msgs__msg__Float32 acc1_msg;
	rclc_executor_add_subscription(
		&executor,
		&acc1_sub,
		&acc1_msg,
		&acc1_sub_callback,
		ON_NEW_DATA
	);
	static std_msgs__msg__Float32 acc2_msg;
	rclc_executor_add_subscription(
		&executor,
		&acc2_sub,
		&acc2_msg,
		&acc2_sub_callback,
		ON_NEW_DATA
	);
	static std_msgs__msg__Float32MultiArray pid_msg;
	static float pid_msg_buf[5];

	pid_msg.data.data     = pid_msg_buf;
	pid_msg.data.capacity = 5;
	pid_msg.data.size     = 0;
	rclc_executor_add_subscription(
		&executor,
		&pid_sub,
		&pid_msg,
		&pid_sub_callback,
		ON_NEW_DATA
	);

	for(;;) {
		rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
		osDelay(10);
	}
}
