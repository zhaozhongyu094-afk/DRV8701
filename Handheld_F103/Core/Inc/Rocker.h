#ifndef HANDSET_ROCKER_H
#define HANDSET_ROCKER_H
#include <stdint.h>
void Rocker_Init(void);
uint8_t Rocker_ReadPacket(uint8_t *packet);
#endif
