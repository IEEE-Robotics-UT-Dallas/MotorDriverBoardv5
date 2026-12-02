/*
 * imu_task.c
 *
 * Runs the BNO085: enables orientation, gyro, accelerometer and
 * magnetometer reports, and pushes each sample into robot_state.
 * Sleeps until the sensor's INT line fires; re-initialises the sensor if
 * it goes quiet.
 */

#include "imu_task.h"

#include "BNO085.h"
#include "config.h"
#include "robot_state.h"

extern SPI_HandleTypeDef hspi2;

static BNO085_t s_bno;
static volatile uint32_t s_last_event_ms;

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == BNO085_INT_PIN) BNO085_INT_Callback(&s_bno);
}

static void on_imu_event(const sh2_SensorValue_t *v)
{
    s_last_event_ms = state_now_ms();
    uint8_t accuracy = v->status & 0x03;

    switch (v->sensorId) {
    case SH2_GAME_ROTATION_VECTOR: {
        const float q[4] = { v->un.gameRotationVector.real, v->un.gameRotationVector.i,
                             v->un.gameRotationVector.j,    v->un.gameRotationVector.k };
        state_set_imu_orientation(q, accuracy);
        break;
    }
    case SH2_GYROSCOPE_CALIBRATED: {
        const float g[3] = { v->un.gyroscope.x, v->un.gyroscope.y, v->un.gyroscope.z };
        state_set_imu_gyro(g);
        break;
    }
    case SH2_ACCELEROMETER: {
        const float a[3] = { v->un.accelerometer.x, v->un.accelerometer.y, v->un.accelerometer.z };
        state_set_imu_accel(a);
        break;
    }
    case SH2_MAGNETIC_FIELD_CALIBRATED: {
        const float m[3] = { v->un.magneticField.x, v->un.magneticField.y, v->un.magneticField.z };
        state_set_imu_mag(m, accuracy);
        break;
    }
    default:
        break;
    }
}

static bool enable_reports(void)
{
    bool ok = true;
    ok &= BNO085_EnableReport(&s_bno, SH2_GAME_ROTATION_VECTOR,      IMU_ORIENTATION_PERIOD_US);
    ok &= BNO085_EnableReport(&s_bno, SH2_GYROSCOPE_CALIBRATED,      IMU_GYRO_PERIOD_US);
    ok &= BNO085_EnableReport(&s_bno, SH2_ACCELEROMETER,             IMU_ACCEL_PERIOD_US);
    ok &= BNO085_EnableReport(&s_bno, SH2_MAGNETIC_FIELD_CALIBRATED, IMU_MAG_PERIOD_US);
    return ok;
}

void StartIMUTask(void *argument)
{
    (void)argument;
    osDelay(100);

    for (;;) {
        if (!BNO085_Init(&s_bno, &hspi2, on_imu_event) || !enable_reports()) {
            BNO085_Close(&s_bno);
            osDelay(500);
            continue;
        }

        s_last_event_ms = state_now_ms();
        while ((state_now_ms() - s_last_event_ms) < IMU_REINIT_MS) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
            BNO085_Service(&s_bno);
            if (BNO085_WasReset(&s_bno)) enable_reports();
        }

        /* Sensor went silent: reset it and start over. */
        BNO085_Close(&s_bno);
    }
}
