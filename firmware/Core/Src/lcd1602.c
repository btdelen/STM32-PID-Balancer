/**
 * @file    lcd1602.c
 * @brief   Non-blocking 4-bit HD44780 16x2 character LCD driver.
 */

#include "lcd1602.h"
#include <stdio.h>

static void lcd_delay_us(uint32_t us)
{
    /* Approximate microsecond delay at 72 MHz without blocking interrupts */
    volatile uint32_t cycles = us * 12U;
    while (cycles-- > 0U) {
        __NOP();
    }
}

static void lcd_write_nibble(uint8_t nibble)
{
    HAL_GPIO_WritePin(LCD_GPIO_PORT, LCD_D4_PIN, (nibble & 0x01U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LCD_GPIO_PORT, LCD_D5_PIN, (nibble & 0x02U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LCD_GPIO_PORT, LCD_D6_PIN, (nibble & 0x04U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LCD_GPIO_PORT, LCD_D7_PIN, (nibble & 0x08U) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(LCD_GPIO_PORT, LCD_E_PIN, GPIO_PIN_SET);
    lcd_delay_us(2U);
    HAL_GPIO_WritePin(LCD_GPIO_PORT, LCD_E_PIN, GPIO_PIN_RESET);
    lcd_delay_us(45U);
}

static void lcd_send_byte(uint8_t value, GPIO_PinState rs_state)
{
    HAL_GPIO_WritePin(LCD_GPIO_PORT, LCD_RS_PIN, rs_state);
    lcd_write_nibble((uint8_t)(value >> 4U));
    lcd_write_nibble((uint8_t)(value & 0x0FU));
}

void LCD1602_Init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = LCD_RS_PIN | LCD_E_PIN | LCD_D4_PIN | LCD_D5_PIN | LCD_D6_PIN | LCD_D7_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LCD_GPIO_PORT, &gpio);

    HAL_GPIO_WritePin(LCD_GPIO_PORT, gpio.Pin, GPIO_PIN_RESET);
    HAL_Delay(40U);

    /* HD44780 4-bit initialization sequence */
    lcd_write_nibble(0x03U);
    HAL_Delay(5U);
    lcd_write_nibble(0x03U);
    lcd_delay_us(150U);
    lcd_write_nibble(0x03U);
    lcd_write_nibble(0x02U);

    lcd_send_byte(0x28U, GPIO_PIN_RESET); /* 4-bit, 2 lines, 5x8 font */
    lcd_send_byte(0x0CU, GPIO_PIN_RESET); /* Display ON, cursor OFF */
    lcd_send_byte(0x06U, GPIO_PIN_RESET); /* Entry mode: increment */
    LCD1602_Clear();
}

void LCD1602_Clear(void)
{
    lcd_send_byte(0x01U, GPIO_PIN_RESET);
    HAL_Delay(2U);
}

void LCD1602_SetCursor(uint8_t row, uint8_t col)
{
    const uint8_t row_offset = (row == 0U) ? 0x00U : 0x40U;
    lcd_send_byte((uint8_t)(0x80U | (row_offset + (col & 0x0FU))), GPIO_PIN_RESET);
}

void LCD1602_Print(const char *str)
{
    while (*str != '\0') {
        lcd_send_byte((uint8_t)(*str++), GPIO_PIN_SET);
    }
}

void LCD1602_ShowStatus(float distance_cm, float setpoint_cm, float servo_deg, bool enabled)
{
    char line1[17];
    char line2[17];

    if (distance_cm < 0.0f) {
        snprintf(line1, sizeof(line1), "POS: --.- SET:%2.0f", setpoint_cm);
    } else {
        snprintf(line1, sizeof(line1), "POS:%4.1f SET:%2.0f ", distance_cm, setpoint_cm);
    }
    snprintf(line2, sizeof(line2), "SRV:%5.1f [%s]", servo_deg, enabled ? "RUN " : "STOP");

    LCD1602_SetCursor(0U, 0U);
    LCD1602_Print(line1);
    LCD1602_SetCursor(1U, 0U);
    LCD1602_Print(line2);
}
