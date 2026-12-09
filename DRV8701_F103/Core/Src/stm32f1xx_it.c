#include "main.h"
#include "stm32f1xx_it.h"
#include "app.h"
#include "bsp_motor.h"
#include "bsp_buzzer.h"

void NMI_Handler(void) {}

void HardFault_Handler(void)
{
    BspMotor_EmergencyStop();
    BspBuzzer_Off();
    while (1) {}
}

void MemManage_Handler(void)
{
    HardFault_Handler();
}

void BusFault_Handler(void)
{
    HardFault_Handler();
}

void UsageFault_Handler(void)
{
    HardFault_Handler();
}

void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart1);
}

void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
    HAL_IncTick();
    HAL_SYSTICK_IRQHandler();
    App_1msTick();
}

void EXTI3_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(NFAULT2_Pin);
}

void EXTI4_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(NFAULT1_Pin);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if ((GPIO_Pin == NFAULT1_Pin) || (GPIO_Pin == NFAULT2_Pin))
    {
        App_FaultInputChanged(GPIO_Pin);
    }
}
