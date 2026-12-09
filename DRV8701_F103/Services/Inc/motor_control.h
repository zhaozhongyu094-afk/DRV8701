#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "bsp_motor.h"

typedef enum
{
    MOTOR_STATE_STOPPED = 0,
    MOTOR_STATE_RUNNING,
    MOTOR_STATE_REVERSING,
    MOTOR_STATE_FAULT
} MotorState_t;

typedef struct
{
    MotorState_t state;
    uint16_t duty_permille;
    int8_t direction;
    uint8_t run_requested;
    int16_t output_permille;
    int32_t encoder_count;
    int32_t speed_rpm;
} MotorStatus_t;

void MotorControl_Init(void);
void MotorControl_Task10ms(void);
void MotorControl_Run(MotorId_t id);
void MotorControl_Stop(MotorId_t id);
void MotorControl_StopAll(void);
void MotorControl_StopAllImmediate(void);
void MotorControl_RestoreLocalPresets(void);
void MotorControl_Toggle(MotorId_t id);
void MotorControl_Reverse(MotorId_t id);
void MotorControl_SetDuty(MotorId_t id, uint16_t permille);
void MotorControl_CommandSigned(MotorId_t id, int16_t permille);
HAL_StatusTypeDef MotorControl_SetSpeed(MotorId_t id, int32_t rpm);
void MotorControl_SetFaultMask(uint8_t mask);
void MotorControl_SetSafetyInhibit(uint8_t inhibited);
void MotorControl_GetStatus(MotorId_t id, MotorStatus_t *status);

#endif
