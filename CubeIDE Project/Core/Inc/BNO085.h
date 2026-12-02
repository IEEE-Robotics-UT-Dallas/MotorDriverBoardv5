/*
 * BNO085.h
 *
 * Driver for the Hillcrest/CEVA BNO085 IMU over SPI on STM32H5
 * using the CEVA sh2 sensor hub driver and FreeRTOS.
 *
 * The INT line (EXTI, falling edge) wakes the owning task; every decoded
 * sensor event is handed to the event callback, so several reports can be
 * enabled at once without losing any.
 */

#pragma once
#include "stm32h5xx_hal.h"
#include "sh2.h"
#include "sh2_SensorValue.h"
#include "sh2_err.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

// ── Pins (from your CubeMX) ──────────────────────────────────────────────────
#define BNO085_CS_PORT      GPIOB
#define BNO085_CS_PIN       GPIO_PIN_2
#define BNO085_RST_PORT     GPIOB
#define BNO085_RST_PIN      GPIO_PIN_12
#define BNO085_INT_PORT     GPIOB
#define BNO085_INT_PIN      GPIO_PIN_10
// ────────────────────────────────────────────────────────────────────────────

typedef void (*BNO085_EventCallback)(const sh2_SensorValue_t *value);

typedef struct {
    SPI_HandleTypeDef   *hspi;
    sh2_Hal_t            hal;
    BNO085_EventCallback on_event;
    TaskHandle_t         task;          /* notified on INT */
    volatile bool        resetOccurred;
} BNO085_t;

/* Call from HAL_GPIO_EXTI_Falling_Callback for BNO085_INT_PIN (ISR context). */
void BNO085_INT_Callback(BNO085_t *dev);

/* Resets the sensor and opens the sh2 session. Must be called from the task
 * that will service the sensor. Enable reports immediately afterwards: with
 * no PS0/WAKE line, writes only get through while the sensor is talking
 * (post-reset, or once a periodic report is running). */
bool BNO085_Init(BNO085_t *dev, SPI_HandleTypeDef *hspi, BNO085_EventCallback on_event);
void BNO085_Close(BNO085_t *dev);

bool BNO085_EnableReport(BNO085_t *dev, sh2_SensorId_t id, uint32_t interval_us);

/* Read and dispatch every packet the sensor has pending. */
void BNO085_Service(BNO085_t *dev);

/* True once after the sensor reports a reset (reports must be re-enabled). */
bool BNO085_WasReset(BNO085_t *dev);
