#include "adc.h"
#include "Rocker.h"
#include "handset_parameters.h"
#include "car_telemetry.h"
#include <string.h>
static uint16_t dma[2],history[2][3];
static volatile uint8_t ready,error;
static uint32_t started,last_scan,last_sample;
static uint8_t running,adc_ok,index,history_count,seen;
static StickSample sample;
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{if(adc==&hadc1) ready=1;}
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc)
{if(adc==&hadc1) error=1;}
static uint16_t Median(uint16_t a,uint16_t b,uint16_t c)
{if(a>b) {uint16_t t=a;a=b;b=t;}if(b>c) {b=c;if(a>b) b=a;}return b;}
void Rocker_Init(void)
{
    memset(&sample,0,sizeof(sample));ready=error=running=index=history_count=seen=0;
    adc_ok=HAL_ADCEx_Calibration_Start(&hadc1)==HAL_OK;last_scan=HAL_GetTick()-10U;
}
void Rocker_Task(void)
{
    uint32_t now=HAL_GetTick();uint8_t i;
    if(ready && running) {
        ready=0;running=0;HAL_ADC_Stop_DMA(&hadc1);
        /* DMA completion can be serviced late. Date the scan at its trigger,
         * and never mix pre-outage joystick positions into the new median. */
        if(dma[0]<=4095 && dma[1]<=4095 && !error && now-started<=CP_ADC_AGE_MS) {
            if(!seen || now-last_sample>CP_ADC_AGE_MS) history_count=index=0;
            for(i=0;i<2;i++) history[i][index]=dma[i];
            index=(index+1U)%3U;if(history_count<3) history_count++;
            for(i=0;i<2;i++) sample.raw[i]=history_count==3?Median(history[i][0],history[i][1],history[i][2]):dma[i];
            last_sample=started;sample.sequence++;seen=1;
        } else { seen=0;history_count=index=0; }
    }
    if(error || (running && now-started>CP_ADC_AGE_MS)) {
        HAL_ADC_Stop_DMA(&hadc1);running=ready=0;seen=0;history_count=index=0;error=0;
    }
    if(adc_ok && !running && now-last_scan>=10U) {
        last_scan=started=now;ready=0;
        if(HAL_ADC_Start_DMA(&hadc1,(uint32_t *)(void *)dma,2)==HAL_OK) running=1;else {seen=0;history_count=index=0;}
    }
}
void Rocker_Get(StickSample *out)
{
    uint32_t age=HAL_GetTick()-last_sample;const StickConfig *p=HandsetParameters_Get();
    *out=sample;out->age_ms=age>65535U?65535U:(uint16_t)age;
    out->raw_valid=seen && age<=CP_ADC_AGE_MS && !error;
    out->valid=out->raw_valid && HandsetParameters_InputReady(p);
    out->throttle=out->valid?Stick_Normalize(out->raw[p->throttle_axis],p,p->throttle_axis,p->throttle_sign):0;
    out->steering=out->valid?Stick_Normalize(out->raw[p->steer_axis],p,p->steer_axis,p->steer_sign):0;
}
