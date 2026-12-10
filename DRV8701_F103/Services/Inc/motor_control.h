#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H
#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "bsp_motor.h"
typedef enum {
    MOTOR_STATE_STOPPED=0, MOTOR_STATE_RUNNING, MOTOR_STATE_REVERSING, MOTOR_STATE_FAULT
} MotorState_t;
typedef struct {
    MotorState_t state;
    uint16_t duty_permille;
    int8_t direction;
    uint8_t run_requested;
    int16_t output_permille; /* physical sign for GetStatus; logical for GetWheelStatus */
    int32_t encoder_count, speed_rpm;
    uint8_t speed_valid;
    uint32_t speed_age_ms;
} MotorStatus_t;
void MotorControl_Init(void);
void MotorControl_Task10ms(void);
/* Internal target submission. The vehicle safety gate is checked at commit. */
void MotorControl_CommandSigned(MotorId_t id, int16_t permille);
void MotorControl_Stop(MotorId_t id);
void MotorControl_StopAll(void);
void MotorControl_StopAllImmediate(void);
void MotorControl_ClampImmediate(uint16_t cap);
void MotorControl_SetFaultMask(uint8_t mask);
void MotorControl_SetSafetyInhibit(uint8_t inhibited);
void MotorControl_ResetSpeedWindow(void);
void MotorControl_GetStatus(MotorId_t id, MotorStatus_t *status);
void MotorControl_GetWheelStatus(uint8_t wheel, MotorStatus_t *status);
HAL_StatusTypeDef MotorControl_SetSpeed(MotorId_t id, int32_t rpm);
#endif
