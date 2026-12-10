#include "ina3221.h"
#include "app_config.h"
#include <string.h>

#define INA3221_REG_CONFIG 0x00U
#define INA3221_CONFIG_DEFAULT 0x7127U
#define INA_IO_TIMEOUT_MS 2U

static I2C_HandleTypeDef *s_i2c;
static uint16_t s_address;
static uint8_t s_ready, s_register;
static Ina3221Sample_t s_partial;
static const uint16_t s_shunt_milliohm[3] = {
    APP_INA_SHUNT_CH1_MILLIOHM, APP_INA_SHUNT_CH2_MILLIOHM,
    APP_INA_SHUNT_CH3_MILLIOHM
};

static HAL_StatusTypeDef Ina_Write16(uint8_t reg, uint16_t value)
{
    uint8_t data[2];
    data[0]=(uint8_t)(value>>8U); data[1]=(uint8_t)value;
    return HAL_I2C_Mem_Write(s_i2c,s_address,reg,I2C_MEMADD_SIZE_8BIT,
                             data,2U,INA_IO_TIMEOUT_MS);
}
static HAL_StatusTypeDef Ina_Read16(uint8_t reg, int16_t *value)
{
    uint8_t data[2];
    HAL_StatusTypeDef status=HAL_I2C_Mem_Read(s_i2c,s_address,reg,
        I2C_MEMADD_SIZE_8BIT,data,2U,INA_IO_TIMEOUT_MS);
    if (status==HAL_OK) *value=(int16_t)(((uint16_t)data[0]<<8U)|data[1]);
    return status;
}
HAL_StatusTypeDef Ina3221_Init(I2C_HandleTypeDef *hi2c,uint8_t address_7bit)
{
    s_i2c=hi2c; s_address=(uint16_t)address_7bit<<1U; s_ready=0U;
    if (!s_i2c || !s_shunt_milliohm[0] || !s_shunt_milliohm[1] ||
        !s_shunt_milliohm[2]) return HAL_ERROR;
    if (HAL_I2C_IsDeviceReady(s_i2c,s_address,1U,INA_IO_TIMEOUT_MS)!=HAL_OK)
        return HAL_ERROR;
    if (Ina_Write16(INA3221_REG_CONFIG,INA3221_CONFIG_DEFAULT)!=HAL_OK)
        return HAL_ERROR;
    s_ready=1U; Ina3221_BeginSample(); return HAL_OK;
}
void Ina3221_BeginSample(void)
{
    s_register=0U; (void)memset(&s_partial,0,sizeof(s_partial));
}
HAL_StatusTypeDef Ina3221_ReadStep(Ina3221Sample_t *sample)
{
    int16_t raw;
    uint8_t ch=(uint8_t)(s_register/2U);
    if (!sample || !s_ready || s_register>=6U) return HAL_ERROR;
    if (Ina_Read16((uint8_t)(1U+s_register),&raw)!=HAL_OK) {
        s_ready=0U; return HAL_ERROR;
    }
    if ((s_register&1U)==0U) {
        /* Signed 13-bit shunt ADC, 40 uV/LSB; retain raw diagnostic voltage. */
        s_partial.shunt_uv[ch]=((int32_t)raw/8)*40;
        s_partial.current_ma[ch]=s_partial.shunt_uv[ch]/s_shunt_milliohm[ch];
    } else {
        /* A negative bus voltage cannot be a usable rail measurement. */
        if (raw<0) { s_ready=0U; return HAL_ERROR; }
        s_partial.bus_mv[ch]=((int32_t)raw/8)*8;
    }
    ++s_register;
    if (s_register<6U) return HAL_BUSY;
    *sample=s_partial;
    return HAL_OK;
}
HAL_StatusTypeDef Ina3221_Read(Ina3221Sample_t *sample)
{
    /* Legacy diagnostic API: bounded six reads, never used in control task. */
    HAL_StatusTypeDef result;
    Ina3221_BeginSample();
    do { result=Ina3221_ReadStep(sample); } while (result==HAL_BUSY);
    return result;
}
uint8_t Ina3221_IsReady(void) { return s_ready; }
