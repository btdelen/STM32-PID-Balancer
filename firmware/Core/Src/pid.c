/**
 * @file    pid.c
 * @brief   Discrete-time PID controller implementation.
 */

#include "pid.h"

static float clampf(float value, float min_val, float max_val)
{
    if (value < min_val) {
        return min_val;
    }
    if (value > max_val) {
        return max_val;
    }
    return value;
}

void PID_Init(PID_Controller *pid, float kp, float ki, float kd, float setpoint,
              float integral_limit, float output_limit)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->setpoint = setpoint;
    pid->integral_limit = integral_limit;
    pid->output_limit = output_limit;
    PID_Reset(pid);
}

void PID_Reset(PID_Controller *pid)
{
    pid->integral = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->initialized = false;
}

void PID_SetGains(PID_Controller *pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

void PID_SetSetpoint(PID_Controller *pid, float setpoint)
{
    pid->setpoint = setpoint;
}

float PID_Compute(PID_Controller *pid, float measurement, float dt_sec)
{
    if (dt_sec <= 0.0f) {
        return 0.0f;
    }

    const float error = pid->setpoint - measurement;

    /* Integral term with symmetric clamping (anti-windup) */
    pid->integral += error * dt_sec;
    pid->integral = clampf(pid->integral, -pid->integral_limit, pid->integral_limit);

    /* Derivative-on-measurement avoids derivative kick on setpoint changes */
    float derivative = 0.0f;
    if (pid->initialized) {
        derivative = -(measurement - pid->prev_measurement) / dt_sec;
    } else {
        pid->initialized = true;
    }
    pid->prev_measurement = measurement;

    const float output = (pid->kp * error) + (pid->ki * pid->integral) + (pid->kd * derivative);
    return clampf(output, -pid->output_limit, pid->output_limit);
}
