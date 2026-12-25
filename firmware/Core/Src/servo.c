/**
 * @file    servo.c
 * @brief   MG996R PWM servo actuator control.
 */

#include "servo.h"

void Servo_Init(Servo_Actuator *servo, TIM_HandleTypeDef *htim, uint32_t channel)
{
    servo->htim = htim;
    servo->channel = channel;
    servo->current_angle_deg = SERVO_NEUTRAL_ANGLE_DEG;

    HAL_TIM_PWM_Start(servo->htim, servo->channel);
    Servo_Center(servo);
}

void Servo_SetAngle(Servo_Actuator *servo, float angle_deg)
{
    if (angle_deg < SERVO_MIN_ANGLE_DEG) {
        angle_deg = SERVO_MIN_ANGLE_DEG;
    } else if (angle_deg > SERVO_MAX_ANGLE_DEG) {
        angle_deg = SERVO_MAX_ANGLE_DEG;
    }

    servo->current_angle_deg = angle_deg;

    const float pulse_span = SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US;
    const uint32_t pulse_us = (uint32_t)(SERVO_MIN_PULSE_US + ((angle_deg / 180.0f) * pulse_span));

    __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, pulse_us);
}

void Servo_Center(Servo_Actuator *servo)
{
    Servo_SetAngle(servo, SERVO_NEUTRAL_ANGLE_DEG);
}

float Servo_GetAngle(const Servo_Actuator *servo)
{
    return servo->current_angle_deg;
}
