#include "pid.h"

void PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;

    PID_Reset(pid);
}

void PID_Reset(PID_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_meas = 0.0f;
    pid->out = 0.0f;
    pid->initialized = 0u;
}

float PID_Update(PID_t *pid, float target, float meas, float dt)
{
    float err;
    float deriv;
    float out;

    if (dt <= 0.0f)
    {
        return pid->out;
    }

    err = target - meas;

    pid->integral += pid->ki * err * dt;
    if (pid->integral > pid->out_max)
    {
        pid->integral = pid->out_max;
    }
    if (pid->integral < pid->out_min)
    {
        pid->integral = pid->out_min;
    }

    if (pid->initialized == 0u)
    {
        pid->prev_meas = meas;
        pid->initialized = 1u;
    }
    deriv = -pid->kd * (meas - pid->prev_meas) / dt;
    pid->prev_meas = meas;

    out = pid->kp * err + pid->integral + deriv;

    if (out > pid->out_max)
    {
        out = pid->out_max;
        if (err > 0.0f)
        {
            pid->integral -= pid->ki * err * dt;
        }
    }
    else if (out < pid->out_min)
    {
        out = pid->out_min;
        if (err < 0.0f)
        {
            pid->integral -= pid->ki * err * dt;
        }
    }

    pid->out = out;
    return out;
}
