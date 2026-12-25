/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c application configuration and pins.
  ******************************************************************************
  */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

/* Application configuration */
#define CONTROL_LOOP_DT_SEC       0.050f   /* 20 Hz deterministic TIM2 period */
#define DEFAULT_PID_KP            2.50f
#define DEFAULT_PID_KI            1.50f
#define DEFAULT_PID_KD            0.12f
#define DEFAULT_SETPOINT_CM       13.0f
#define PID_INTEGRAL_LIMIT        25.0f
#define PID_OUTPUT_LIMIT_DEG      45.0f
#define APP_ENABLE_LCD1602        1

/* Pin definitions (STM32F103C8T6 Blue Pill) */
#define SHARP_SENSOR_PIN          GPIO_PIN_1
#define SHARP_SENSOR_GPIO_PORT    GPIOA

#define SERVO_PWM_PIN             GPIO_PIN_8
#define SERVO_PWM_GPIO_PORT       GPIOA

#define UART_TX_PIN               GPIO_PIN_9
#define UART_RX_PIN               GPIO_PIN_10
#define UART_GPIO_PORT            GPIOA

#define STATUS_LED_PIN            GPIO_PIN_13
#define STATUS_LED_GPIO_PORT      GPIOC

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);
void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
