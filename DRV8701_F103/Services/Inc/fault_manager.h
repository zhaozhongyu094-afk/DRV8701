#ifndef FAULT_MANAGER_H
#define FAULT_MANAGER_H

#include <stdint.h>

void FaultManager_Init(void);
void FaultManager_Task10ms(void);
void FaultManager_OnInterrupt(uint16_t gpio_pin);
uint8_t FaultManager_GetActive(void);
uint8_t FaultManager_GetLatched(void);
uint8_t FaultManager_InhibitMask(void);
uint8_t FaultManager_InStartupFilter(void);
uint8_t FaultManager_Clear(void);
uint8_t FaultManager_ClearMask(uint8_t mask);

#endif
