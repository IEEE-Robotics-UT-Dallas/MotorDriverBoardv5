/*
 * tusb_config.h
 *
 * TinyUSB configuration: single CDC-ACM ("virtual COM port") device on the
 * STM32H562 USB_DRD_FS peripheral (PA11 = DM, PA12 = DP), running under FreeRTOS.
 */

#ifndef TUSB_CONFIG_H_
#define TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

//--------------------------------------------------------------------+
// Common
//--------------------------------------------------------------------+
#define CFG_TUSB_MCU              OPT_MCU_STM32H5
#define CFG_TUSB_OS               OPT_OS_FREERTOS
#define CFG_TUSB_DEBUG            0

#define CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_ALIGN        __attribute__ ((aligned(4)))

//--------------------------------------------------------------------+
// Device
//--------------------------------------------------------------------+
#define CFG_TUD_ENABLED           1
#define CFG_TUD_MAX_SPEED         OPT_MODE_FULL_SPEED
#define CFG_TUD_ENDPOINT0_SIZE    64

#define CFG_TUD_CDC               1
#define CFG_TUD_MSC               0
#define CFG_TUD_HID               0
#define CFG_TUD_MIDI              0
#define CFG_TUD_VENDOR            0

// Full-speed bulk endpoints are 64 bytes. The FIFOs are sized to hold a
// couple of full micro-ROS (XRCE-DDS) serial frames in each direction.
#define CFG_TUD_CDC_EP_BUFSIZE    64
#define CFG_TUD_CDC_RX_BUFSIZE    2048
#define CFG_TUD_CDC_TX_BUFSIZE    2048

#ifdef __cplusplus
}
#endif

#endif /* TUSB_CONFIG_H_ */
