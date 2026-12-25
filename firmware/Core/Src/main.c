/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Single-axis Ball-on-Beam PID Balancer firmware (STM32F103C8T6).
  ******************************************************************************
  */

#include "main.h"
#include "pid.h"
#include "sensor.h"
#include "servo.h"
#include "lcd1602.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/* Peripheral handles */
ADC_HandleTypeDef  hadc1;
TIM_HandleTypeDef  htim1; /* 50 Hz Servo PWM on PA8 (TIM1_CH1) */
TIM_HandleTypeDef  htim2; /* 20 Hz deterministic PID loop timer */
UART_HandleTypeDef huart1;

/* Subsystem instances */
static PID_Controller g_pid;
static SharpSensor    g_sensor;
static Servo_Actuator g_servo;

/* Control loop state */
static volatile bool g_control_tick_pending = false;
static volatile bool g_pid_enabled = true;

/* Double-buffered UART command receiver */
#define UART_CMD_BUF_SIZE 64U
static uint8_t       g_uart_rx_byte = 0U;
static char          g_uart_rx_line[UART_CMD_BUF_SIZE];
static uint8_t       g_uart_rx_idx = 0U;
static char          g_pending_cmd[UART_CMD_BUF_SIZE];
static volatile bool g_cmd_ready = false;

/* Private function prototypes */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
static void Process_UartCommand(char *cmd);

int __io_putchar(int ch)
{
    uint8_t byte = (uint8_t)ch;
    HAL_UART_Transmit(&huart1, &byte, 1U, HAL_MAX_DELAY);
    return ch;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2) {
        g_control_tick_pending = true;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        const char ch = (char)g_uart_rx_byte;

        if (ch == '\r') {
            /* Ignore carriage return in CRLF line endings */
        } else if (ch == '\n') {
            g_uart_rx_line[g_uart_rx_idx] = '\0';
            if (!g_cmd_ready && g_uart_rx_idx > 0U) {
                memcpy(g_pending_cmd, g_uart_rx_line, (size_t)g_uart_rx_idx + 1U);
                g_cmd_ready = true;
            }
            g_uart_rx_idx = 0U;
        } else if (g_uart_rx_idx < (UART_CMD_BUF_SIZE - 1U)) {
            g_uart_rx_line[g_uart_rx_idx++] = ch;
        } else {
            /* Overflow protection: reset line buffer */
            g_uart_rx_idx = 0U;
        }

        HAL_UART_Receive_IT(&huart1, &g_uart_rx_byte, 1U);
    }
}

static void Process_UartCommand(char *cmd)
{
    if (strncmp(cmd, "SET_PID:", 8U) == 0) {
        float p_new = 0.0f;
        float i_new = 0.0f;
        float d_new = 0.0f;

        if (sscanf(cmd + 8, "P%f,I%f,D%f", &p_new, &i_new, &d_new) == 3) {
            PID_SetGains(&g_pid, p_new, i_new, d_new);
            printf("PID Updated: P=%.2f, I=%.2f, D=%.2f\r\n",
                   g_pid.kp, g_pid.ki, g_pid.kd);
        }
    } else if (strncmp(cmd, "SET_SETPOINT:", 13U) == 0) {
        float new_setpoint = 0.0f;
        if (sscanf(cmd + 13, "%f", &new_setpoint) == 1) {
            if (new_setpoint >= SENSOR_MIN_DISTANCE_CM && new_setpoint <= SENSOR_MAX_DISTANCE_CM) {
                PID_SetSetpoint(&g_pid, new_setpoint);
                printf("Setpoint Updated: %.2f cm\r\n", g_pid.setpoint);
            }
        }
    } else if (strcmp(cmd, "START_CONTROL") == 0) {
        PID_Reset(&g_pid);
        g_pid_enabled = true;
        printf("Control STARTED\r\n");
    } else if (strcmp(cmd, "STOP_CONTROL") == 0) {
        g_pid_enabled = false;
        Servo_Center(&g_servo);
        printf("Control STOPPED\r\n");
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_ADC1_Init();
    MX_TIM1_Init();
    MX_TIM2_Init();
    MX_USART1_UART_Init();

    HAL_ADCEx_Calibration_Start(&hadc1);
    HAL_ADC_Start(&hadc1);

    PID_Init(&g_pid, DEFAULT_PID_KP, DEFAULT_PID_KI, DEFAULT_PID_KD,
             DEFAULT_SETPOINT_CM, PID_INTEGRAL_LIMIT, PID_OUTPUT_LIMIT_DEG);
    Sensor_Init(&g_sensor, &hadc1);
    Servo_Init(&g_servo, &htim1, TIM_CHANNEL_1);

#if APP_ENABLE_LCD1602
    LCD1602_Init();
#endif

    HAL_UART_Receive_IT(&huart1, &g_uart_rx_byte, 1U);
    HAL_TIM_Base_Start_IT(&htim2);

    char local_cmd[UART_CMD_BUF_SIZE];
    char tx_buffer[96];
    uint8_t lcd_divider = 0U;

    while (1) {
        /* 1. Process incoming serial commands immediately */
        if (g_cmd_ready) {
            __disable_irq();
            memcpy(local_cmd, g_pending_cmd, sizeof(local_cmd));
            g_cmd_ready = false;
            __enable_irq();

            Process_UartCommand(local_cmd);
        }

        /* 2. Execute deterministic 20 Hz (dt = 50 ms) control & telemetry step */
        if (g_control_tick_pending) {
            g_control_tick_pending = false;

            const float distance_cm = Sensor_ReadFilteredCm(&g_sensor);

            if (distance_cm >= 0.0f && g_pid_enabled) {
                const float pid_offset_deg = PID_Compute(&g_pid, distance_cm, CONTROL_LOOP_DT_SEC);
                Servo_SetAngle(&g_servo, SERVO_NEUTRAL_ANGLE_DEG + pid_offset_deg);
            }

            /* Active-low onboard PC13 LED: ON when ball is within 10..20 cm window */
            if (distance_cm > 10.0f && distance_cm < 20.0f) {
                HAL_GPIO_WritePin(STATUS_LED_GPIO_PORT, STATUS_LED_PIN, GPIO_PIN_RESET);
            } else {
                HAL_GPIO_WritePin(STATUS_LED_GPIO_PORT, STATUS_LED_PIN, GPIO_PIN_SET);
            }

            const int len = snprintf(tx_buffer, sizeof(tx_buffer),
                                     "POS:%.2f,SET:%.2f,SERVO:%.2f\r\n",
                                     distance_cm, g_pid.setpoint, Servo_GetAngle(&g_servo));
            if (len > 0) {
                HAL_UART_Transmit(&huart1, (uint8_t *)tx_buffer, (uint16_t)len, 20U);
            }

#if APP_ENABLE_LCD1602
            if (++lcd_divider >= 5U) {
                lcd_divider = 0U;
                LCD1602_ShowStatus(distance_cm, g_pid.setpoint, Servo_GetAngle(&g_servo), g_pid_enabled);
            }
#else
            (void)lcd_divider;
#endif
        }
    }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9; /* 8 MHz * 9 = 72 MHz */
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2; /* 36 MHz APB1, 72 MHz APB1 timers */
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1; /* 72 MHz APB2 */
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }

    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6; /* 72 MHz / 6 = 12 MHz ADC clock */
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_GPIO_Init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    HAL_GPIO_WritePin(STATUS_LED_GPIO_PORT, STATUS_LED_PIN, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = STATUS_LED_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(STATUS_LED_GPIO_PORT, &GPIO_InitStruct);
}

static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    hadc1.Instance = ADC1;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.ContinuousConvMode = ENABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        Error_Handler();
    }

    sConfig.Channel = ADC_CHANNEL_1;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_71CYCLES_5;
    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_TIM1_Init(void)
{
    TIM_OC_InitTypeDef sConfigOC = {0};

    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 72 - 1;   /* 72 MHz / 72 = 1 MHz (1 us tick) */
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = 20000 - 1;   /* 20,000 us = 20 ms (50 Hz servo PWM) */
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) {
        Error_Handler();
    }

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1500;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    HAL_TIM_MspPostInit(&htim1);
}

static void MX_TIM2_Init(void)
{
    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 7200 - 1; /* 72 MHz / 7200 = 10 kHz (0.1 ms tick) */
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 500 - 1;     /* 500 * 0.1 ms = 50.0 ms (20.00 Hz) */
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_USART1_UART_Init(void)
{
    huart1.Instance = USART1;
    huart1.Init.BaudRate = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}
