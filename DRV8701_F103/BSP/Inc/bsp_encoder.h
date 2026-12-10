#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <stdint.h>
#include "bsp_motor.h"

typedef struct {
    int32_t count;
    int32_t delta;
    uint32_t elapsed_ms;
} EncoderSample_t;

void BspEncoder_Init(void);
void BspEncoder_Service1ms(void);
int32_t BspEncoder_GetCount(MotorId_t id);
uint32_t BspEncoder_LastSampleMs(void);
void BspEncoder_Read(MotorId_t id, EncoderSample_t *sample);
int32_t BspEncoder_TakeDelta(MotorId_t id);
void BspEncoder_Reset(MotorId_t id);

#endif
