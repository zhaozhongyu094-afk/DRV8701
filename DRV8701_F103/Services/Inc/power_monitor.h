#ifndef POWER_MONITOR_H
#define POWER_MONITOR_H

#include <stdint.h>

typedef struct
{
    uint8_t ready;
    uint8_t sample_valid;
    int32_t bus_mv[3];
    int32_t current_ma[3];
    int32_t raw_shunt_uv[3];
    int32_t power_mw[3];
    uint32_t sample_tick;
    uint32_t age_ms;
    uint8_t channel_valid_mask;
    uint8_t current_calibrated; /* zero until shunts/gain are physically verified */
} PowerStatus_t;

void PowerMonitor_Init(void);
void PowerMonitor_Task100ms(void);
/* At most one bounded register read per foreground pass. */
void PowerMonitor_Service(void);
void PowerMonitor_GetStatus(PowerStatus_t *status);

#endif
