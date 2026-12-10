#ifndef REMOTE_TEST_GPIO_H
#define REMOTE_TEST_GPIO_H
#include "main.h"
typedef unsigned GPIO_PinState;
#define GPIOA ((void *)2)
#define CE_Pin 1U
#define CSN_Pin 2U
#define SCK_Pin 4U
#define MOSI_Pin 8U
#define MISO_Pin 16U
void HAL_GPIO_WritePin(void *port,uint16_t pin,GPIO_PinState state);
#endif
