/**
 * @file    pid.h
 * @brief   Discrete-time PID controller with anti-windup and derivative-on-measurement.
 */

#ifndef PID_H
#define PID_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float setpoint;

    float integral;
    float prev_measurement;
    bool  initialized;

    float integral_limit;
    float output_limit;
} PID_Controller;

void  PID_Init(PID_Controller *pid, float kp, float ki, float kd, float setpoint,
               float integral_limit, float output_limit);
void  PID_Reset(PID_Controller *pid);
void  PID_SetGains(PID_Controller *pid, float kp, float ki, float kd);
void  PID_SetSetpoint(PID_Controller *pid, float setpoint);
float PID_Compute(PID_Controller *pid, float measurement, float dt_sec);

#ifdef __cplusplus
}
#endif

#endif /* PID_H */
