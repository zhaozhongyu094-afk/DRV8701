#include "power_monitor.h"
#include "app_config.h"
#include "ina3221.h"
#include "main.h"
#include <string.h>

static PowerStatus_t s_status;
static uint32_t s_retry_tick;
static uint8_t s_sampling;

void PowerMonitor_Init(void)
{
    (void)memset(&s_status,0,sizeof(s_status));
    s_sampling=0U;
    s_retry_tick=HAL_GetTick();
#if APP_FEATURE_INA3221
    s_status.ready=(Ina3221_Init(&hi2c2,0x40U)==HAL_OK)?1U:0U;
#endif
}
void PowerMonitor_Task100ms(void)
{
#if APP_FEATURE_INA3221
    uint32_t now=HAL_GetTick();
    if (!s_status.ready) {
        if (now-s_retry_tick<APP_POWER_RETRY_MS) return;
        s_retry_tick=now;
        s_status.ready=(Ina3221_Init(&hi2c2,0x40U)==HAL_OK)?1U:0U;
        return;
    }
    if (!s_sampling) { Ina3221_BeginSample(); s_sampling=1U; }
#endif
}
void PowerMonitor_Service(void)
{
#if APP_FEATURE_INA3221
    Ina3221Sample_t sample;
    HAL_StatusTypeDef result;
    uint8_t i;
    if (!s_sampling) return;
    result=Ina3221_ReadStep(&sample);
    if (result==HAL_BUSY) return;
    s_sampling=0U;
    if (result!=HAL_OK) {
        s_status.ready=s_status.sample_valid=s_status.channel_valid_mask=0U;
        s_retry_tick=HAL_GetTick();
        return;
    }
    for (i=0U;i<3U;++i) {
        s_status.bus_mv[i]=sample.bus_mv[i];
        s_status.current_ma[i]=sample.current_ma[i];
        s_status.raw_shunt_uv[i]=sample.shunt_uv[i];
        s_status.power_mw[i]=(int32_t)((int64_t)sample.bus_mv[i]*sample.current_ma[i]/1000);
    }
    s_status.sample_tick=HAL_GetTick();
    s_status.sample_valid=1U;
    s_status.channel_valid_mask=7U;
    s_status.current_calibrated=0U;
#endif
}
void PowerMonitor_GetStatus(PowerStatus_t *status)
{
    if (!status) return;
    *status=s_status;
    status->age_ms=HAL_GetTick()-s_status.sample_tick;
    if (!status->sample_valid || status->age_ms>APP_POWER_STALE_MS) {
        status->sample_valid=0U; status->channel_valid_mask=0U;
    }
}
