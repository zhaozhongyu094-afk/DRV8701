#ifndef POWER_MONITOR_H
#define POWER_MONITOR_H

#include <stdint.h>

typedef struct
{
    uint8_t ready;
    uint8_t sample_valid;
    int32_t bus_mv[3];
    int32_t current_ma[3];
} PowerStatus_t;

void PowerMonitor_Init(void);
void PowerMonitor_Task100ms(void);
void PowerMonitor_GetStatus(PowerStatus_t *status);

#endif
