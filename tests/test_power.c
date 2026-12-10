#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "main.h"
#include "app_config.h"
#include "ina3221.h"
#include "power_monitor.h"
I2C_HandleTypeDef hi2c2;
static uint32_t tick;
static uint16_t registers[7];
static unsigned probes,writes,reads,last_register,fail_register;
static uint8_t disconnected;
uint32_t HAL_GetTick(void) {return tick;}
static void Address(I2C_HandleTypeDef *h,uint16_t address,uint32_t timeout)
{assert(h==&hi2c2 && address==0x80U && timeout==2U);}
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *h,uint16_t address,uint32_t trials,uint32_t timeout)
{Address(h,address,timeout);assert(trials==1U);++probes;return disconnected?HAL_ERROR:HAL_OK;}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h,uint16_t address,uint16_t reg,uint16_t width,uint8_t *data,uint16_t len,uint32_t timeout)
{Address(h,address,timeout);assert(reg==0U && width==I2C_MEMADD_SIZE_8BIT && len==2U);assert(data[0]==0x71U&&data[1]==0x27U);++writes;return disconnected?HAL_ERROR:HAL_OK;}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h,uint16_t address,uint16_t reg,uint16_t width,uint8_t *data,uint16_t len,uint32_t timeout)
{
    Address(h,address,timeout);assert(reg>=1U&&reg<=6U&&width==I2C_MEMADD_SIZE_8BIT&&len==2U);
    ++reads;last_register=reg;
    if(disconnected||fail_register==reg)return HAL_ERROR;
    data[0]=(uint8_t)(registers[reg]>>8U);data[1]=(uint8_t)registers[reg];return HAL_OK;
}
static void Samples(void)
{
    registers[1]=20U*8U;registers[2]=5000U;
    registers[3]=(uint16_t)(int16_t)(-30*8);registers[4]=12400U;
    registers[5]=76U*8U;registers[6]=24000U;
}
static void Init(uint32_t now)
{tick=now;probes=writes=reads=last_register=fail_register=disconnected=0;Samples();PowerMonitor_Init();assert(probes==1U&&writes==1U&&!reads);}
static PowerStatus_t Status(void){PowerStatus_t s;PowerMonitor_GetStatus(&s);return s;}
static void Complete(void)
{
    unsigned i;
    PowerMonitor_Task100ms();
    for(i=1;i<=6;++i){unsigned before=reads;PowerMonitor_Service();assert(reads==before+1U&&last_register==i);++tick;}
    {unsigned before=reads;PowerMonitor_Service();assert(reads==before);}
}
static void DriverAtomic(void)
{
    Ina3221Sample_t sample,before;unsigned i;
    Init(0U);memset(&sample,0x55,sizeof(sample));before=sample;Ina3221_BeginSample();
    for(i=1U;i<6U;++i){assert(Ina3221_ReadStep(&sample)==HAL_BUSY);assert(last_register==i&&!memcmp(&sample,&before,sizeof(sample)));}
    assert(Ina3221_ReadStep(&sample)==HAL_OK&&last_register==6U);
    assert(sample.bus_mv[0]==5000&&sample.bus_mv[1]==12400&&sample.bus_mv[2]==24000);
    assert(sample.shunt_uv[0]==800&&sample.shunt_uv[1]==-1200&&sample.shunt_uv[2]==3040);
    assert(sample.current_ma[0]==80&&sample.current_ma[1]==-120&&sample.current_ma[2]==304);
    assert(Ina3221_ReadStep(&sample)==HAL_ERROR);assert(Ina3221_ReadStep(0)==HAL_ERROR);
    puts("PASS INA signed shunt decoding, units and atomic six-register completion");
}
static void MonitorAtomic(void)
{
    unsigned i;PowerStatus_t p,old;
    Init(100U);assert(!Status().sample_valid);PowerMonitor_Task100ms();
    for(i=1;i<6;++i){unsigned before=reads;PowerMonitor_Service();assert(reads==before+1U&&last_register==i);assert(!Status().sample_valid);PowerMonitor_Task100ms();++tick;}
    PowerMonitor_Service();p=Status();assert(p.sample_valid&&p.ready&&p.channel_valid_mask==7U&&!p.current_calibrated);
    assert(p.power_mw[0]==400&&p.power_mw[1]==-1488&&p.power_mw[2]==7296);
    assert(p.sample_tick==105U&&!p.age_ms);
    old=p;registers[1]=100U*8U;PowerMonitor_Task100ms();
    for(i=0;i<5;++i){PowerMonitor_Service();p=Status();assert(p.current_ma[0]==old.current_ma[0]&&p.sample_tick==old.sample_tick);++tick;}
    PowerMonitor_Service();p=Status();assert(p.current_ma[0]==400&&p.sample_tick==110U&&p.power_mw[0]==2000);
    tick=p.sample_tick+APP_POWER_STALE_MS;assert(Status().sample_valid);
    ++tick;p=Status();assert(!p.sample_valid&&!p.channel_valid_mask&&p.age_ms==501U);
    PowerMonitor_GetStatus(0);
    puts("PASS one-register service budget, complete sample replacement and stale validity");
}
static void ErrorRetry(void)
{
    PowerStatus_t p;unsigned n;
    Init(200U);Complete();assert(Status().sample_valid);
    PowerMonitor_Task100ms();PowerMonitor_Service();fail_register=2U;PowerMonitor_Service();
    p=Status();assert(!p.ready&&!p.sample_valid&&!p.channel_valid_mask);
    n=probes;tick+=APP_POWER_RETRY_MS-1U;PowerMonitor_Task100ms();assert(probes==n);
    ++tick;fail_register=0;PowerMonitor_Task100ms();assert(probes==n+1U&&Status().ready&&!Status().sample_valid);
    Complete();assert(Status().sample_valid);
    registers[2]=0xfff8U;PowerMonitor_Task100ms();PowerMonitor_Service();PowerMonitor_Service();
    assert(!Status().ready&&!Status().sample_valid);
    puts("PASS mid-sample I2C failure, 1000ms retry backoff and invalid negative bus rejection");
}
static void InitFailureAndWrap(void)
{
    unsigned n;
    tick=2000;disconnected=1;probes=writes=reads=0;PowerMonitor_Init();assert(!Status().ready&&!writes);
    n=probes;tick=2999;PowerMonitor_Task100ms();assert(probes==n);tick=3000;PowerMonitor_Task100ms();assert(probes==n+1U);
    disconnected=0;tick=4000;Samples();PowerMonitor_Task100ms();Complete();assert(Status().sample_valid);
    Init(UINT32_MAX-10U);Complete();assert(Status().sample_valid);
    tick+=500U;assert(!Status().sample_valid); /* six loop increments include one ms after completion */
    puts("PASS disconnected boot retry and unsigned tick-wrap freshness");
}
int main(void){DriverAtomic();MonitorAtomic();ErrorRetry();InitFailureAndWrap();return 0;}
