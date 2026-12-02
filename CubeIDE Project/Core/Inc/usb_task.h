/*
 * usb_task.h
 *
 * USB device (TinyUSB CDC-ACM) bring-up and service task.
 */

#ifndef INC_USB_TASK_H_
#define INC_USB_TASK_H_

#include <stdbool.h>
#include "cmsis_os.h"

extern osThreadId_t usbTaskHandle;
extern const osThreadAttr_t usbTask_attributes;

/* FreeRTOS task: configures the USB clock/power, starts TinyUSB, then runs tud_task() forever. */
void StartUSBTask(void *argument);

/* True once TinyUSB has been initialised by StartUSBTask. */
bool usb_stack_ready(void);

#endif /* INC_USB_TASK_H_ */
