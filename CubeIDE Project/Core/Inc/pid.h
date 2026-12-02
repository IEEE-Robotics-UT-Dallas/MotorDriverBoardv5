/*
 * pid.h
 *
 * PID with feedforward and derivative-on-measurement. Pure C, no HAL.
 */

#ifndef INC_PID_H_
#define INC_PID_H_

typedef struct {
    float kp;
    float ki;
    float kd;
    float kf;       /* feedforward gain on the setpoint      */
    float i_limit;  /* clamp on the integral accumulator      */
} PidGains;

typedef struct {
    float integral;
    float prev_measurement;
} PidState;

void  pid_reset(PidState *s);
float pid_update(PidState *s, const PidGains *g, float setpoint, float measurement, float dt);

#endif /* INC_PID_H_ */
