/**
 * @file    lcd1602.h
 * @brief   4-bit HD44780 16x2 character LCD driver (PB15=E, PB14=RS, PB13..PB10=D4..D7).
 */

#ifndef LCD1602_H
#define LCD1602_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define LCD_GPIO_PORT  GPIOB
#define LCD_D7_PIN     GPIO_PIN_10
#define LCD_D6_PIN     GPIO_PIN_11
#define LCD_D5_PIN     GPIO_PIN_12
#define LCD_D4_PIN     GPIO_PIN_13
#define LCD_RS_PIN     GPIO_PIN_14
#define LCD_E_PIN      GPIO_PIN_15

void LCD1602_Init(void);
void LCD1602_Clear(void);
void LCD1602_SetCursor(uint8_t row, uint8_t col);
void LCD1602_Print(const char *str);
void LCD1602_ShowStatus(float distance_cm, float setpoint_cm, float servo_deg, bool enabled);

#ifdef __cplusplus
}
#endif

#endif /* LCD1602_H */
