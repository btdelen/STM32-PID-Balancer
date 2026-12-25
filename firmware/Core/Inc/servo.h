/**
 * @file    servo.h
 * @brief   MG996R PWM servo driver using STM32 timer output compare.
 */

#ifndef SERVO_H
#define SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

#define SERVO_NEUTRAL_ANGLE_DEG  90.0f
#define SERVO_MIN_ANGLE_DEG      30.0f
#define SERVO_MAX_ANGLE_DEG      150.0f
#define SERVO_MIN_PULSE_US       500.0f
#define SERVO_MAX_PULSE_US       2500.0f

typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t           channel;
    float              current_angle_deg;
} Servo_Actuator;

void  Servo_Init(Servo_Actuator *servo, TIM_HandleTypeDef *htim, uint32_t channel);
void  Servo_SetAngle(Servo_Actuator *servo, float angle_deg);
void  Servo_Center(Servo_Actuator *servo);
float Servo_GetAngle(const Servo_Actuator *servo);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_H */
