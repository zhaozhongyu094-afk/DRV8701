#include "power_monitor.h"
#include "app_config.h"
#include "ina3221.h"
#include "main.h"
#include <string.h>

static PowerStatus_t s_status;

void PowerMonitor_Init(void)
{
    (void)memset(&s_status, 0, sizeof(s_status));
#if APP_FEATURE_INA3221
    s_status.ready = (Ina3221_Init(&hi2c2, 0x40U) == HAL_OK) ? 1U : 0U;
#endif
}

void PowerMonitor_Task100ms(void)
{
#if APP_FEATURE_INA3221
    Ina3221Sample_t sample;
    uint8_t i;
    if (s_status.ready == 0U)
    {
        s_status.ready = (Ina3221_Init(&hi2c2, 0x40U) == HAL_OK) ? 1U : 0U;
        return;
    }
    if (Ina3221_Read(&sample) != HAL_OK)
    {
        s_status.ready = 0U;
        s_status.sample_valid = 0U;
        return;
    }
    for (i = 0U; i < 3U; ++i)
    {
        s_status.bus_mv[i] = sample.bus_mv[i];
        s_status.current_ma[i] = sample.current_ma[i];
    }
    s_status.sample_valid = 1U;
#endif
}

void PowerMonitor_GetStatus(PowerStatus_t *status)
{
    if (status != 0) *status = s_status;
}
