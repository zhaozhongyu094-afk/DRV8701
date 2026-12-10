#ifndef REMOTE_TEST_ADC_H
#define REMOTE_TEST_ADC_H
#include "main.h"
typedef struct { uint32_t unused; } ADC_HandleTypeDef;
typedef enum { HAL_OK=0,HAL_ERROR=1 } HAL_StatusTypeDef;
extern ADC_HandleTypeDef hadc1;
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *adc);
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *adc,uint32_t *data,uint32_t count);
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *adc);
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc);
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc);
#endif
