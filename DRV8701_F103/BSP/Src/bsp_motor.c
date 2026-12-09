#include "bsp_motor.h"
#include "main.h"

static volatile int16_t s_output[MOTOR_COUNT];

static uint32_t Motor_Channel(MotorId_t id)
{
    return (id == MOTOR_1) ? TIM_CHANNEL_1 : TIM_CHANNEL_2;
}

static GPIO_TypeDef *Motor_DirPort(MotorId_t id)
{
    return (id == MOTOR_1) ? MOTOR1_DIR_GPIO_Port : MOTOR2_DIR_GPIO_Port;
}

static uint16_t Motor_DirPin(MotorId_t id)
{
    return (id == MOTOR_1) ? MOTOR1_DIR_Pin : MOTOR2_DIR_Pin;
}

void BspMotor_Init(void)
{
    s_output[MOTOR_1] = 0;
    s_output[MOTOR_2] = 0;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0U);
    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }
}

void BspMotor_SetOutput(MotorId_t id, int16_t duty)
{
    uint32_t pulse;
    if (id >= MOTOR_COUNT)
    {
        return;
    }
    if (duty > 1000) duty = 1000;
    if (duty < -1000) duty = -1000;
    if (((s_output[id] < 0) && (duty > 0)) || ((s_output[id] > 0) && (duty < 0)))
    {
        __HAL_TIM_SET_COMPARE(&htim2, Motor_Channel(id), 0U);
    }
    HAL_GPIO_WritePin(Motor_DirPort(id), Motor_DirPin(id),
                      (duty >= 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    pulse = ((uint32_t)((duty < 0) ? -duty : duty) * (__HAL_TIM_GET_AUTORELOAD(&htim2) + 1U)) / 1000U;
    __HAL_TIM_SET_COMPARE(&htim2, Motor_Channel(id), pulse);
    s_output[id] = duty;
}

void BspMotor_Stop(MotorId_t id)
{
    if (id < MOTOR_COUNT)
    {
        __HAL_TIM_SET_COMPARE(&htim2, Motor_Channel(id), 0U);
        s_output[id] = 0;
    }
}

void BspMotor_StopAll(void)
{
    BspMotor_Stop(MOTOR_1);
    BspMotor_Stop(MOTOR_2);
}

void BspMotor_EmergencyStop(void)
{
    TIM2->CCR1 = 0U;
    TIM2->CCR2 = 0U;
    s_output[MOTOR_1] = 0;
    s_output[MOTOR_2] = 0;
}

int16_t BspMotor_GetOutput(MotorId_t id)
{
    return (id < MOTOR_COUNT) ? s_output[id] : 0;
}
