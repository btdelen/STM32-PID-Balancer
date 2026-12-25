/**
 * @file    sensor.c
 * @brief   Sharp GP2Y0A60SZ0F distance linearization and low-pass filtering.
 */

#include "sensor.h"
#include <math.h>

void Sensor_Init(SharpSensor *sensor, ADC_HandleTypeDef *hadc)
{
    sensor->hadc = hadc;
    sensor->filtered_cm = -1.0f;
    sensor->filter_initialized = false;
}

float Sensor_RawToCm(uint16_t raw_adc)
{
    /* Guard against zero ADC counts to prevent division-by-zero / inf in powf() */
    if (raw_adc == 0U) {
        return -1.0f;
    }

    const float voltage = ((float)raw_adc * 3.3f) / 4096.0f;
    if (voltage < 0.05f) {
        return -1.0f;
    }

    const float distance_cm = 12.08f * powf(voltage, -1.058f);

    if (distance_cm < SENSOR_MIN_DISTANCE_CM || distance_cm > SENSOR_MAX_DISTANCE_CM) {
        return -1.0f;
    }

    return distance_cm;
}

float Sensor_ReadFilteredCm(SharpSensor *sensor)
{
    uint32_t adc_acc = 0U;
    uint32_t valid_samples = 0U;

    for (uint32_t i = 0U; i < SENSOR_OVERSAMPLE_COUNT; i++) {
        if (HAL_ADC_PollForConversion(sensor->hadc, 5U) == HAL_OK) {
            adc_acc += HAL_ADC_GetValue(sensor->hadc);
            valid_samples++;
        }
    }

    if (valid_samples == 0U) {
        return -1.0f;
    }

    const uint16_t mean_adc = (uint16_t)(adc_acc / valid_samples);
    const float raw_cm = Sensor_RawToCm(mean_adc);

    if (raw_cm < 0.0f) {
        return -1.0f;
    }

    /* First-order exponential moving average (EMA) low-pass filter */
    if (!sensor->filter_initialized) {
        sensor->filtered_cm = raw_cm;
        sensor->filter_initialized = true;
    } else {
        sensor->filtered_cm = (SENSOR_EMA_ALPHA * raw_cm) +
                              ((1.0f - SENSOR_EMA_ALPHA) * sensor->filtered_cm);
    }

    return sensor->filtered_cm;
}
