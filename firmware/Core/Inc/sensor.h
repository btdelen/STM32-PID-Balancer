/**
 * @file    sensor.h
 * @brief   Sharp GP2Y0A60SZ0F analog IR distance sensor driver with oversampling and EMA filtering.
 */

#ifndef SENSOR_H
#define SENSOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define SENSOR_MIN_DISTANCE_CM   4.0f
#define SENSOR_MAX_DISTANCE_CM   30.0f
#define SENSOR_OVERSAMPLE_COUNT  8U
#define SENSOR_EMA_ALPHA         0.35f

typedef struct {
    ADC_HandleTypeDef *hadc;
    float              filtered_cm;
    bool               filter_initialized;
} SharpSensor;

void  Sensor_Init(SharpSensor *sensor, ADC_HandleTypeDef *hadc);
float Sensor_RawToCm(uint16_t raw_adc);
float Sensor_ReadFilteredCm(SharpSensor *sensor);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_H */
