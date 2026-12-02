/*
 * board.h
 *
 * Hardware access for the drivetrain board: motor PWM/direction, encoders,
 * current and battery sensing, DRV current-limit DACs, driver sleep and
 * nFAULT pins. Everything that touches a HAL handle lives here.
 *
 * Motors are addressed by PORT (0..5) as labelled on the board; ports 0-3
 * have encoders.
 */

#ifndef INC_BOARD_H_
#define INC_BOARD_H_

#include <stdbool.h>
#include <stdint.h>

void    board_init(void);                 /* start PWM, encoders, ADC, DACs; drivers asleep */

void    board_set_drivers_enabled(bool enabled);   /* nSLEEP */
void    board_set_duty(int port, float duty);      /* -1..1, sign = direction */
void    board_set_current_limits(float drive_a, float accessory_a);

int32_t board_encoder_delta(int port);    /* counts since last call, ports 0-3 */
float   board_motor_current(int port);    /* A */
float   board_battery_voltage(void);      /* V, unfiltered */

/* True if the ADC finished at least one full scan since the previous call.
 * Call once per control period. */
bool    board_adc_alive(void);

bool    board_drive_nfault(void);         /* true = DRV nFAULT asserted (low) */
bool    board_accessory_nfault(void);

#endif /* INC_BOARD_H_ */
