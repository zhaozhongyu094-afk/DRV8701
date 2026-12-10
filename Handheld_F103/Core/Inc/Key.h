#ifndef HANDSET_KEYS_H
#define HANDSET_KEYS_H
#include <stdint.h>
#define KEY_K1_CLICK 1U
#define KEY_K2_CLICK 2U
#define KEY_K1_HOLD 4U
#define KEY_STOP 8U
#define KEY_CHORD 16U
#define KEY_OVERFLOW 32U
void Key_Init(void);
void Key_Service1ms(void);
void Key_SetChordAllowed(uint8_t allowed);
uint8_t Key_GetEvents(void);
uint8_t Key_IsHeld(void);
#endif
