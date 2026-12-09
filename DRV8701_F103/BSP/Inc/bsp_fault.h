#ifndef BSP_FAULT_H
#define BSP_FAULT_H

#include <stdint.h>

#define BSP_FAULT_MOTOR1       (1U << 0)
#define BSP_FAULT_MOTOR2       (1U << 1)

uint8_t BspFault_ReadActive(void);

#endif
