/*
 * usb_task.c
 *
 * Brings up the STM32H562 USB_DRD_FS peripheral (PA11 = USB_DM, PA12 = USB_DP)
 * and runs the TinyUSB device stack in its own FreeRTOS task.
 *
 * Clocking: USB needs an accurate 48 MHz. We use the internal HSI48 oscillator,
 * trimmed continuously by the CRS against the host's 1 kHz USB SOF packets, so
 * no extra PLL setup is needed and SYSCLK (PLL1 from HSE) is untouched.
 */

#include "usb_task.h"

#include "main.h"
#include "stm32h5xx_hal.h"
#include "tusb.h"

osThreadId_t usbTaskHandle;
const osThreadAttr_t usbTask_attributes = {
  .name = "usbTask",
  .priority = (osPriority_t) osPriorityAboveNormal,
  .stack_size = 512 * 4
};

static volatile bool usb_ready = false;

bool usb_stack_ready(void) {
  return usb_ready;
}

static void usb_hw_init(void) {
  /* 1. HSI48 on (leave every other oscillator and the PLLs alone) */
  RCC_OscInitTypeDef osc = {0};
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSI48;
  osc.HSI48State = RCC_HSI48_ON;
  osc.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
    Error_Handler();
  }

  /* 2. CRS: lock HSI48 to USB start-of-frame */
  __HAL_RCC_CRS_CLK_ENABLE();
  RCC_CRSInitTypeDef crs = {0};
  crs.Prescaler = RCC_CRS_SYNC_DIV1;
  crs.Source = RCC_CRS_SYNC_SOURCE_USB;
  crs.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  crs.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000, 1000);
  crs.ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT;
  crs.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
  HAL_RCCEx_CRSConfig(&crs);

  /* 3. USB kernel clock = HSI48 */
  RCC_PeriphCLKInitTypeDef clk = {0};
  clk.PeriphClockSelection = RCC_PERIPHCLK_USB;
  clk.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;
  if (HAL_RCCEx_PeriphCLKConfig(&clk) != HAL_OK) {
    Error_Handler();
  }

  /* 4. Pins. USB_DM/USB_DP are "additional functions" on the H5 - the USB
   *    block takes them over directly, no alternate-function mapping needed.
   *    Just make sure nothing else (e.g. a leftover UART4 config) is driving
   *    them: return them to their reset (analog) state. */
  HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11 | GPIO_PIN_12);

  /* 5. USB transceiver supply + peripheral clock */
  HAL_PWREx_EnableVddUSB();
  __HAL_RCC_USB_CLK_ENABLE();

  /* 6. IRQ priority must be numerically >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY
   *    because the TinyUSB ISR posts to a FreeRTOS queue. TinyUSB enables the IRQ itself. */
  HAL_NVIC_SetPriority(USB_DRD_FS_IRQn, 6, 0);
}

void StartUSBTask(void *argument) {
  (void) argument;

  usb_hw_init();

  tusb_rhport_init_t dev_init = {
    .role = TUSB_ROLE_DEVICE,
    .speed = TUSB_SPEED_AUTO
  };
  if (!tusb_init(0, &dev_init)) {
    Error_Handler();
  }
  usb_ready = true;

  for (;;) {
    /* Blocks on TinyUSB's event queue until the ISR has something for us. */
    tud_task();
  }
}

/* USB global interrupt. If you ever enable USB in CubeMX, untick
 * "Generate IRQ handler" for it (NVIC > Code generation) or delete this one. */
void USB_DRD_FS_IRQHandler(void) {
  tusb_int_handler(0, true);
}
