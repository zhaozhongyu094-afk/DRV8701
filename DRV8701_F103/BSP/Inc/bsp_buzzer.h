#ifndef BSP_BUZZER_H
#define BSP_BUZZER_H

#include <stdint.h>

void BspBuzzer_Init(void);
void BspBuzzer_Off(void);
uint8_t BspBuzzer_Beep(uint16_t duration_ms);
uint16_t BspBuzzer_RemainingMs(void);
void BspBuzzer_Service1ms(void);

#endif
