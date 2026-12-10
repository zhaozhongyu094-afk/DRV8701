#ifndef PARAMETERS_H
#define PARAMETERS_H
#include <stdint.h>
#include "stm32f1xx_hal.h"

typedef struct {
    uint8_t motor_id;           /* physical M1/M2: 0/1 */
    int8_t drive_polarity;      /* physical output / vehicle-forward */
    uint8_t encoder_id;         /* independent TIM3/TIM4: 0/1 */
    int8_t encoder_sign;
    uint16_t cpr;               /* output wheel counts/revolution; 0 = unset */
    uint8_t encoder_verified;
} WheelParameters_t;
typedef struct {
    WheelParameters_t wheel[2]; /* logical LEFT/RIGHT */
    uint16_t remote_limit;
    uint8_t wheel_verified;
} AppParameters_t;

void Parameters_Init(void);
const AppParameters_t *Parameters_Get(void);
void Parameters_GetCopy(AppParameters_t *out);
void Parameters_Defaults(AppParameters_t *out);
uint8_t Parameters_Validate(const AppParameters_t *p);
/* Full candidate replacement: only maintenance/calibration, always stopped. */
HAL_StatusTypeDef Parameters_Set(const AppParameters_t *p);
HAL_StatusTypeDef Parameters_Save(void);
uint32_t Parameters_Revision(void);
uint8_t Parameters_Dirty(void);
uint8_t Parameters_WasMigrated(void);
/* Only VehicleControl's checked limit path may call this. */
HAL_StatusTypeDef Parameters_SetRemoteLimit(uint16_t permille);
#define WHEEL_LEFT_REVERSED 1U
#define WHEEL_RIGHT_REVERSED 2U
uint8_t Parameters_DefaultWheelMask(void);
uint8_t Parameters_WheelMask(void);
#endif
