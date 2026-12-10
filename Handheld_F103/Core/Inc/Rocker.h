#ifndef HANDSET_ROCKER_H
#define HANDSET_ROCKER_H
#include <stdint.h>
typedef struct {
    uint16_t raw[2],age_ms;
    int16_t throttle,steering;
    uint32_t sequence;
    uint8_t raw_valid,valid;
} StickSample;
void Rocker_Init(void);
void Rocker_Task(void);
void Rocker_Get(StickSample *out);
#endif
