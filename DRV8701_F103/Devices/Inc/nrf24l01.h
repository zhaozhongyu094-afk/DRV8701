#ifndef NRF24L01_H
#define NRF24L01_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

HAL_StatusTypeDef Nrf24_Init(SPI_HandleTypeDef *hspi);
uint8_t Nrf24_IsReady(void);
/* Foreground only. Check idle PRX register readback without changing FIFOs. */
uint8_t Nrf24_Healthy(void);
/* Cumulative since MCU reset, including failed recovery attempts. */
uint32_t Nrf24_SpiErrors(void);
uint32_t Nrf24_MaxRetries(void);
HAL_StatusTypeDef Nrf24_Send(const uint8_t *data, uint8_t length);
HAL_StatusTypeDef Nrf24_SendTelemetry(const uint8_t *data, uint8_t length);
uint8_t Nrf24_Receive(uint8_t *data, uint8_t capacity);
void Nrf24_EnterReceive(void);
void Nrf24_Service(void);
uint8_t Nrf24_Busy(void);
void Nrf24_FlushRx(void);

#endif
