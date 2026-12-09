#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include <stdint.h>

typedef enum
{
    MOTOR_1 = 0,
    MOTOR_2 = 1,
    MOTOR_COUNT = 2
} MotorId_t;

void BspMotor_Init(void);
void BspMotor_SetOutput(MotorId_t id, int16_t signed_duty_permille);
void BspMotor_Stop(MotorId_t id);
void BspMotor_StopAll(void);
void BspMotor_EmergencyStop(void);
int16_t BspMotor_GetOutput(MotorId_t id);

#endif
