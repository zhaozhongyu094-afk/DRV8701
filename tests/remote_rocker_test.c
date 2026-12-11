#include <assert.h>
#include <stdio.h>
#include "adc.h"
#include "Rocker.h"
#include "handset_parameters.h"
#include "car_protocol_v2.h"
ADC_HandleTypeDef hadc1;
static StickConfig config;
static uint32_t tick,starts,hardware_calibrations;
static uint16_t *dma_sink;
static HAL_StatusTypeDef calibration_result=HAL_OK,start_result=HAL_OK;
uint32_t HAL_GetTick(void) {return tick;}
const StickConfig *HandsetParameters_Get(void) {return &config;}
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *adc)
{assert(adc==&hadc1);hardware_calibrations++;return calibration_result;}
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *adc,uint32_t *data,uint32_t count)
{assert(adc==&hadc1 && count==2);starts++;dma_sink=(uint16_t *)(void *)data;return start_result;}
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *adc)
{assert(adc==&hadc1);return HAL_OK;}
static void scan(uint16_t a,uint16_t b)
{
    tick+=10;Rocker_Task();assert(dma_sink);
    dma_sink[0]=a;dma_sink[1]=b;HAL_ADC_ConvCpltCallback(&hadc1);Rocker_Task();
}
int main(void)
{
    StickSample s;unsigned i;uint32_t old;
    HandsetParameters_Defaults(&config);tick=100;Rocker_Init();Rocker_Get(&s);
    assert(!s.valid && !s.raw_valid && hardware_calibrations==1);
    scan(2048,2048);Rocker_Get(&s);
    assert(s.raw_valid && s.valid && !s.throttle && !s.steering && !config.cal_valid);
    /* Actual DMA samples near both edges of the original neutral regions must
     * not block driving, or manufacture a saved calibration record. */
    for(i=0;i<3;i++) scan(1851,1951);
    Rocker_Get(&s);assert(s.valid && !s.throttle && !s.steering);
    for(i=0;i<3;i++) scan(2150,2150);
    Rocker_Get(&s);assert(s.valid && !s.throttle && !s.steering);
    for(i=0;i<3;i++) scan(1900,2000);
    Rocker_Get(&s);assert(s.valid && !s.throttle && !s.steering);
    assert(!config.cal_valid);
    for(i=0;i<3;i++) scan(2048,4095);
    Rocker_Get(&s);assert(s.valid && s.throttle==1000 && !s.steering);
    scan(4096,2000);Rocker_Get(&s);assert(!s.valid && !s.raw_valid && !s.throttle);
    scan(2000,2050);Rocker_Get(&s);assert(s.valid && !s.throttle);
    /* Loaded configuration is used as-is; no preset override occurs here. */
    config.center[1]=1800;config.max[1]=3600;config.min[1]=100;config.throttle_sign=-1;
    for(i=0;i<3;i++) scan(2048,3600);
    Rocker_Get(&s);assert(s.valid && s.throttle==-1000);
    config.max[1]=config.center[1]+100;Rocker_Get(&s);assert(s.raw_valid && !s.valid && !s.throttle);
    config.max[1]=3600;tick+=CP_ADC_AGE_MS+1;Rocker_Get(&s);assert(!s.raw_valid && !s.valid && !s.throttle);
    scan(2048,1800);HAL_ADC_ErrorCallback(&hadc1);Rocker_Get(&s);assert(!s.valid && !s.raw_valid);
    Rocker_Task();Rocker_Get(&s);assert(!s.valid);
    start_result=HAL_ERROR;tick+=10;Rocker_Task();Rocker_Get(&s);assert(!s.valid);
    calibration_result=HAL_ERROR;start_result=HAL_OK;old=starts;Rocker_Init();tick+=100;Rocker_Task();
    Rocker_Get(&s);assert(!s.valid && starts==old && hardware_calibrations==2);
    /* A delayed DMA callback cannot refresh a scan triggered before the gap.
     * Fresh deflection after the outage must not be filtered into a false center. */
    calibration_result=HAL_OK;HandsetParameters_Defaults(&config);Rocker_Init();
    for(i=0;i<3;i++) scan(2000,2050);
    tick+=10;Rocker_Task();
    dma_sink[0]=2000;dma_sink[1]=2050;tick+=CP_ADC_AGE_MS+1;
    HAL_ADC_ConvCpltCallback(&hadc1);Rocker_Task();Rocker_Get(&s);
    assert(!s.valid && !s.raw_valid);
    dma_sink[1]=4095;HAL_ADC_ConvCpltCallback(&hadc1);Rocker_Task();Rocker_Get(&s);
    assert(s.valid && s.throttle==1000);
    /* No transfer in flight: foreground suspension also retires filter history. */
    for(i=0;i<3;i++) scan(2000,2050);
    tick+=CP_ADC_AGE_MS+1;scan(2000,4095);Rocker_Get(&s);
    assert(s.valid && s.throttle==1000);
    puts("PASS actual Rocker DMA: calibration, mapping, scan age, outage recovery and ADC errors");
    return 0;
}
