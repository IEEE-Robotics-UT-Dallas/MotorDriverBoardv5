/*
 * board.c
 */

#include "board.h"

#include <math.h>

#include "stm32h5xx_hal.h"
#include "config.h"

extern ADC_HandleTypeDef hadc1;
extern DAC_HandleTypeDef hdac1;
extern TIM_HandleTypeDef htim1, htim2, htim3, htim4, htim5, htim8;

typedef struct {
    TIM_HandleTypeDef *pwm_tim;
    uint32_t           pwm_channel;
    GPIO_TypeDef      *ph_port;
    uint16_t           ph_pin;
    TIM_HandleTypeDef *encoder_tim;   /* NULL for accessory ports */
} MotorPort;

static const MotorPort s_ports[] = {
    { &htim8, TIM_CHANNEL_1, GPIOC, GPIO_PIN_4,  &htim5 },
    { &htim8, TIM_CHANNEL_2, GPIOC, GPIO_PIN_5,  &htim3 },
    { &htim8, TIM_CHANNEL_3, GPIOD, GPIO_PIN_2,  &htim2 },
    { &htim8, TIM_CHANNEL_4, GPIOC, GPIO_PIN_12, &htim4 },
    { &htim1, TIM_CHANNEL_1, GPIOC, GPIO_PIN_13, NULL   },
    { &htim1, TIM_CHANNEL_2, GPIOC, GPIO_PIN_14, NULL   },
};
#define NUM_PORTS ((int)(sizeof s_ports / sizeof s_ports[0]))

#define NSLEEP_PORT     GPIOC
#define NSLEEP_PIN      GPIO_PIN_11
#define DRV_NFAULT_PORT GPIOC
#define DRV_NFAULT_PIN  GPIO_PIN_10
#define ACC_NFAULT_PORT GPIOB
#define ACC_NFAULT_PIN  GPIO_PIN_0

/* ADC scan order (see MX_ADC1_Init): 6 IPROPI currents by port, then battery. */
#define ADC_NUM_CHANNELS 7
#define ADC_IDX_BATTERY  6
static volatile uint16_t s_adc[ADC_NUM_CHANNELS];

/* 12-bit, 3.3 V full scale, IPROPI 450 uA/A into 1 kOhm. */
#define ADC_TO_VOLTS      (3.3f / 4095.0f)
#define CURRENT_PER_LSB_A (ADC_TO_VOLTS / (0.000450f * 1000.0f))

static uint16_t s_last_encoder[NUM_PORTS];

void board_init(void)
{
    board_set_drivers_enabled(false);

    for (int i = 0; i < NUM_PORTS; i++) {
        __HAL_TIM_SET_COMPARE(s_ports[i].pwm_tim, s_ports[i].pwm_channel, 0);
        HAL_TIM_PWM_Start(s_ports[i].pwm_tim, s_ports[i].pwm_channel);
        if (s_ports[i].encoder_tim) {
            HAL_TIM_Encoder_Start(s_ports[i].encoder_tim, TIM_CHANNEL_ALL);
            s_last_encoder[i] = (uint16_t)__HAL_TIM_GET_COUNTER(s_ports[i].encoder_tim);
        }
    }

    HAL_DAC_Start(&hdac1, DAC_CHANNEL_1);
    HAL_DAC_Start(&hdac1, DAC_CHANNEL_2);
    board_set_current_limits(DRV_HW_CURRENT_LIMIT_A, ACC_HW_CURRENT_LIMIT_A);

    /* Continuous scan into a circular buffer. The buffer is simply read when
     * needed, so the DMA half/complete interrupts (which would otherwise
     * fire ~170k times a second) are switched off. */
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc, ADC_NUM_CHANNELS);
    __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_TC | DMA_IT_HT);
    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_EOS);
}

void board_set_drivers_enabled(bool enabled)
{
    HAL_GPIO_WritePin(NSLEEP_PORT, NSLEEP_PIN, enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void board_set_duty(int port, float duty)
{
    if (port < 0 || port >= NUM_PORTS) return;
    if (!(duty == duty)) duty = 0.0f;           /* NaN guard */
    if (duty > 1.0f) duty = 1.0f;
    if (duty < -1.0f) duty = -1.0f;

    const MotorPort *m = &s_ports[port];
    uint32_t compare = (uint32_t)(fabsf(duty) * (float)m->pwm_tim->Init.Period);
    HAL_GPIO_WritePin(m->ph_port, m->ph_pin, duty > 0.0f ? GPIO_PIN_SET : GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(m->pwm_tim, m->pwm_channel, compare);
}

static uint32_t amps_to_dac(float amps)
{
    float code = amps / CURRENT_PER_LSB_A;
    if (code <= 0.0f) return 0;
    if (code >= 4095.0f) return 4095;
    return (uint32_t)code;
}

void board_set_current_limits(float drive_a, float accessory_a)
{
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, amps_to_dac(drive_a));
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_2, DAC_ALIGN_12B_R, amps_to_dac(accessory_a));
}

int32_t board_encoder_delta(int port)
{
    if (port < 0 || port >= NUM_PORTS || !s_ports[port].encoder_tim) return 0;
    /* Works for the 16- and 32-bit timers alike as long as fewer than 32767
     * counts pass between calls (~45 wheel revs per ms - never). */
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(s_ports[port].encoder_tim);
    int16_t delta = (int16_t)(uint16_t)(now - s_last_encoder[port]);
    s_last_encoder[port] = now;
    return delta;
}

float board_motor_current(int port)
{
    if (port < 0 || port >= NUM_PORTS) return 0.0f;
    return (float)s_adc[port] * CURRENT_PER_LSB_A;
}

float board_battery_voltage(void)
{
    return (float)s_adc[ADC_IDX_BATTERY] * ADC_TO_VOLTS * BATT_DIVIDER_RATIO;
}

bool board_adc_alive(void)
{
    /* EOS is set by hardware at the end of every scan and nothing else
     * clears it, so "set since we last cleared it" == "ADC still running". */
    bool alive = __HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_EOS) != 0;
    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_EOS);
    return alive;
}

bool board_drive_nfault(void)
{
    return HAL_GPIO_ReadPin(DRV_NFAULT_PORT, DRV_NFAULT_PIN) == GPIO_PIN_RESET;
}

bool board_accessory_nfault(void)
{
    return HAL_GPIO_ReadPin(ACC_NFAULT_PORT, ACC_NFAULT_PIN) == GPIO_PIN_RESET;
}
