#ifndef INA3221_H
#define INA3221_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

typedef struct
{
    int32_t bus_mv[3];
    int32_t shunt_uv[3];
    int32_t current_ma[3];
} Ina3221Sample_t;

HAL_StatusTypeDef Ina3221_Init(I2C_HandleTypeDef *hi2c, uint8_t address_7bit);
HAL_StatusTypeDef Ina3221_Read(Ina3221Sample_t *sample);
void Ina3221_BeginSample(void);
/* HAL_BUSY: partial sample; HAL_OK: all six registers read; HAL_ERROR: invalid. */
HAL_StatusTypeDef Ina3221_ReadStep(Ina3221Sample_t *sample);
uint8_t Ina3221_IsReady(void);

#endif
