#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <stdint.h>

void Communication_Init(void);
uint8_t Communication_GetRadioAge(uint32_t *age_ms);
uint8_t Communication_GetControlAge(uint32_t *age_ms);
void Communication_Task10ms(void);
void Communication_Poll(void);
void Communication_UartRxComplete(void);
void Communication_SendText(const char *text);
uint8_t Communication_IsRadioReady(void);

#endif
