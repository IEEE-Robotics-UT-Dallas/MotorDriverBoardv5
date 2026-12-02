/*
 * pid.c
 */

#include "pid.h"

void pid_reset(PidState *s)
{
    s->integral = 0.0f;
    s->prev_measurement = 0.0f;
}

float pid_update(PidState *s, const PidGains *g, float setpoint, float measurement, float dt)
{
    float error = setpoint - measurement;

    s->integral += error * dt;
    if (s->integral > g->i_limit)       s->integral = g->i_limit;
    else if (s->integral < -g->i_limit) s->integral = -g->i_limit;

    /* Derivative on measurement avoids a kick when the setpoint steps. */
    float derivative = -(measurement - s->prev_measurement) / dt;
    s->prev_measurement = measurement;

    return g->kp * error
         + g->ki * s->integral
         + g->kd * derivative
         + g->kf * setpoint;
}
