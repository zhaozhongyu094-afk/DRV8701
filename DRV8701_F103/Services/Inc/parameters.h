#ifndef PARAMETERS_H
#define PARAMETERS_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

typedef struct
{
    uint16_t default_duty[2];
    uint16_t max_duty[2];
    uint16_t encoder_cpr[2];
    uint16_t current_limit_ma[2];
} AppParameters_t;

void Parameters_Init(void);
const AppParameters_t *Parameters_Get(void);
HAL_StatusTypeDef Parameters_Set(const AppParameters_t *parameters);
HAL_StatusTypeDef Parameters_Save(void);

#define WHEEL_LEFT_REVERSED  1U
#define WHEEL_RIGHT_REVERSED 2U
uint8_t Parameters_DefaultWheelMask(void);
uint8_t Parameters_WheelMask(void);
HAL_StatusTypeDef Parameters_SaveWheelMask(uint8_t mask);

#endif
