#include "adc.h"
#include "Rocker.h"

static uint16_t samples[2];
static volatile uint8_t ready;
static uint8_t calibrated;

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{
    if (adc == &hadc1) ready = 1;
}

static void StartScan(void)
{
    ready = 0;
    (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(void *)samples, 2);
}

void Rocker_Init(void)
{
    calibrated = (HAL_ADCEx_Calibration_Start(&hadc1) == HAL_OK);
    if (calibrated) StartScan();
}

/* Preserve the archived handset's two centers and five thresholds per side. */
static uint8_t AxisCode(uint16_t adc, uint16_t first_neutral)
{
    if (adc < first_neutral) {
        if (adc <= 350) return 5;
        if (adc <= 850) return 4;
        if (adc <= 1250) return 3;
        if (adc <= 1550) return 2;
        return 1;
    }
    if (adc <= 2150) return 0;
    if (adc <= 2550) return 0x11;
    if (adc <= 3000) return 0x12;
    if (adc <= 3450) return 0x13;
    if (adc <= 3850) return 0x14;
    return 0x15;
}

uint8_t Rocker_ReadPacket(uint8_t *packet)
{
    uint8_t valid = ready;
    packet[0] = packet[1] = 0;
    if (!calibrated) return 0;
    if (valid) {
        packet[0] = AxisCode(samples[0], 1851); /* PA3, steering */
        packet[1] = AxisCode(samples[1], 1951); /* PA5, throttle */
    } else {
        (void)HAL_ADC_Stop_DMA(&hadc1);
    }
    StartScan();
    return valid;
}
