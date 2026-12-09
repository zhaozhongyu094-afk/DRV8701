#include "bsp_fault.h"
#include "board.h"

uint8_t BspFault_ReadActive(void)
{
    uint8_t mask = 0U;
    if (HAL_GPIO_ReadPin(NFAULT1_GPIO_Port, NFAULT1_Pin) == GPIO_PIN_RESET) mask |= BSP_FAULT_MOTOR1;
    if (HAL_GPIO_ReadPin(NFAULT2_GPIO_Port, NFAULT2_Pin) == GPIO_PIN_RESET) mask |= BSP_FAULT_MOTOR2;
    return mask;
}
