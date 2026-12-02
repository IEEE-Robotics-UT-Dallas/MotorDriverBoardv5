/*
 * BNO085.c
 *
 * Driver for the Hillcrest/CEVA BNO085 IMU over SPI on STM32H5
 * using the CEVA sh2 sensor hub driver and FreeRTOS.
 */

#include "BNO085.h"
#include "core_cm33.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static BNO085_t *s_dev = NULL;

#define INT_HEADER_WAIT_MS   1     /* no data pending -> give up quickly     */
#define INT_PAYLOAD_WAIT_MS  10
#define INT_WRITE_WAIT_MS    200
#define INT_OPEN_WAIT_MS     500

// ── Microsecond clock (DWT), accumulated so it doesn't wrap every 17 s ───────
static uint32_t s_dwt_last, s_dwt_rem, s_us;

static void dwt_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_dwt_last = DWT->CYCCNT;
}

static uint32_t dwt_get_us(void) {
    uint32_t cpu_mhz = SystemCoreClock / 1000000u;
    uint32_t now = DWT->CYCCNT;
    uint32_t cycles = (now - s_dwt_last) + s_dwt_rem;
    s_dwt_last = now;
    s_us += cycles / cpu_mhz;
    s_dwt_rem = cycles % cpu_mhz;
    return s_us;
}

// ── CS / RST / INT ────────────────────────────────────────────────────────────
static inline void cs_low(void)   { HAL_GPIO_WritePin(BNO085_CS_PORT,  BNO085_CS_PIN,  GPIO_PIN_RESET); }
static inline void cs_high(void)  { HAL_GPIO_WritePin(BNO085_CS_PORT,  BNO085_CS_PIN,  GPIO_PIN_SET);   }
static inline void rst_low(void)  { HAL_GPIO_WritePin(BNO085_RST_PORT, BNO085_RST_PIN, GPIO_PIN_RESET); }
static inline void rst_high(void) { HAL_GPIO_WritePin(BNO085_RST_PORT, BNO085_RST_PIN, GPIO_PIN_SET);   }
static inline bool int_asserted(void) {
    return HAL_GPIO_ReadPin(BNO085_INT_PORT, BNO085_INT_PIN) == GPIO_PIN_RESET;
}

void BNO085_INT_Callback(BNO085_t *dev) {
    if (dev == NULL || dev->task == NULL) return;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(dev->task, &woken);
    portYIELD_FROM_ISR(woken);
}

/* INT is level-triggered (held low until serviced), so the pin is the
 * truth; the EXTI notification just wakes us without polling. */
static bool wait_for_int(uint32_t timeout_ms) {
    uint32_t start = HAL_GetTick();
    for (;;) {
        if (int_asserted()) return true;
        if ((HAL_GetTick() - start) >= timeout_ms) return false;
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1));
    }
}

// ── SPI ───────────────────────────────────────────────────────────────────────
static bool spi_transfer(uint8_t *buf, size_t len) {
    if (s_dev->hspi->State != HAL_SPI_STATE_READY) {
        HAL_SPI_Abort(s_dev->hspi);
        return false;
    }
    cs_low();
    HAL_StatusTypeDef r = HAL_SPI_TransmitReceive(s_dev->hspi, buf, buf, len, 100);
    cs_high();
    if (r != HAL_OK) {
        HAL_SPI_Abort(s_dev->hspi);
        return false;
    }
    return true;
}

// ── sh2 HAL ───────────────────────────────────────────────────────────────────
static int spihal_open(sh2_Hal_t *self) {
    (void)self;
    return wait_for_int(INT_OPEN_WAIT_MS) ? 0 : -1;
}

static void spihal_close(sh2_Hal_t *self) { (void)self; }

static int spihal_read(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len, uint32_t *t_us) {
    (void)self;
    if (!wait_for_int(INT_HEADER_WAIT_MS)) return 0;   /* nothing pending */

    memset(pBuffer, 0, 4);
    if (!spi_transfer(pBuffer, 4)) return 0;

    uint16_t packet_size = ((uint16_t)pBuffer[0] | ((uint16_t)pBuffer[1] << 8)) & ~0x8000;
    if (packet_size == 0 || packet_size > len) return 0;

    /* The sensor re-asserts INT and resends the full packet (header included). */
    if (!wait_for_int(INT_PAYLOAD_WAIT_MS)) return 0;

    memset(pBuffer, 0, packet_size);
    if (!spi_transfer(pBuffer, packet_size)) return 0;

    if (t_us) *t_us = dwt_get_us();
    return (int)packet_size;
}

static int spihal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len) {
    (void)self;
    if (!wait_for_int(INT_WRITE_WAIT_MS)) return 0;
    if (!spi_transfer(pBuffer, len)) return 0;
    return (int)len;
}

static uint32_t hal_get_time_us(sh2_Hal_t *self) {
    (void)self;
    return dwt_get_us();
}

// ── sh2 callbacks ─────────────────────────────────────────────────────────────
static void hal_callback(void *cookie, sh2_AsyncEvent_t *pEvent) {
    (void)cookie;
    if (pEvent->eventId == SH2_RESET && s_dev)
        s_dev->resetOccurred = true;
}

static void sensor_handler(void *cookie, sh2_SensorEvent_t *event) {
    (void)cookie;
    sh2_SensorValue_t value;
    if (s_dev && s_dev->on_event && sh2_decodeSensorEvent(&value, event) == SH2_OK)
        s_dev->on_event(&value);
}

// ── Public API ────────────────────────────────────────────────────────────────
bool BNO085_Init(BNO085_t *dev, SPI_HandleTypeDef *hspi, BNO085_EventCallback on_event) {
    memset(dev, 0, sizeof(*dev));
    dev->hspi = hspi;
    dev->on_event = on_event;
    dev->task = xTaskGetCurrentTaskHandle();
    s_dev = dev;

    dwt_init();

    cs_high();
    rst_low();
    osDelay(10);
    rst_high();
    osDelay(300);

    dev->hal.open      = spihal_open;
    dev->hal.close     = spihal_close;
    dev->hal.read      = spihal_read;
    dev->hal.write     = spihal_write;
    dev->hal.getTimeUs = hal_get_time_us;

    if (sh2_open(&dev->hal, hal_callback, NULL) != SH2_OK) return false;

    /* Enable reports straight after this returns. This board has no
     * PS0/WAKE line, so the host can only write while the sensor holds INT
     * low: during its post-reset chatter, or once a periodic report runs. */
    sh2_setSensorCallback(sensor_handler, NULL);
    return true;
}

void BNO085_Close(BNO085_t *dev) {
    (void)dev;
    sh2_close();
}

bool BNO085_EnableReport(BNO085_t *dev, sh2_SensorId_t id, uint32_t interval_us) {
    (void)dev;
    sh2_SensorConfig_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.reportInterval_us = interval_us;
    return sh2_setSensorConfig(id, &cfg) == SH2_OK;
}

void BNO085_Service(BNO085_t *dev) {
    (void)dev;
    /* Each sh2_service() call reads at most one packet. */
    int n = 0;
    do {
        sh2_service();
    } while (int_asserted() && ++n < 16);
}

bool BNO085_WasReset(BNO085_t *dev) {
    bool r = dev->resetOccurred;
    dev->resetOccurred = false;
    return r;
}
