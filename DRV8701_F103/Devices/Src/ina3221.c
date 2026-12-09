#include "ina3221.h"
#include <string.h>

#define INA3221_REG_CONFIG       0x00U
#define INA3221_REG_SHUNT_CH1    0x01U
#define INA3221_REG_BUS_CH1      0x02U
#define INA3221_CONFIG_DEFAULT   0x7127U
#define INA3221_SHUNT_MILLIOHM   10

static I2C_HandleTypeDef *s_i2c;
static uint16_t s_address;
static uint8_t s_ready;

static HAL_StatusTypeDef Ina_Write16(uint8_t reg, uint16_t value)
{
    uint8_t data[2];
    data[0] = (uint8_t)(value >> 8U);
    data[1] = (uint8_t)value;
    return HAL_I2C_Mem_Write(s_i2c, s_address, reg, I2C_MEMADD_SIZE_8BIT, data, 2U, 50U);
}

static HAL_StatusTypeDef Ina_Read16(uint8_t reg, int16_t *value)
{
    uint8_t data[2];
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(s_i2c, s_address, reg,
                                                I2C_MEMADD_SIZE_8BIT, data, 2U, 50U);
    if (status == HAL_OK) *value = (int16_t)(((uint16_t)data[0] << 8U) | data[1]);
    return status;
}

HAL_StatusTypeDef Ina3221_Init(I2C_HandleTypeDef *hi2c, uint8_t address_7bit)
{
    s_i2c = hi2c;
    s_address = (uint16_t)address_7bit << 1U;
    s_ready = 0U;
    if (HAL_I2C_IsDeviceReady(s_i2c, s_address, 2U, 50U) != HAL_OK) return HAL_ERROR;
    if (Ina_Write16(INA3221_REG_CONFIG, INA3221_CONFIG_DEFAULT) != HAL_OK) return HAL_ERROR;
    s_ready = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef Ina3221_Read(Ina3221Sample_t *sample)
{
    uint8_t channel;
    int16_t raw_shunt;
    int16_t raw_bus;
    if ((sample == 0) || (s_ready == 0U)) return HAL_ERROR;
    (void)memset(sample, 0, sizeof(*sample));
    for (channel = 0U; channel < 3U; ++channel)
    {
        uint8_t shunt_reg = (uint8_t)(INA3221_REG_SHUNT_CH1 + (channel * 2U));
        uint8_t bus_reg = (uint8_t)(INA3221_REG_BUS_CH1 + (channel * 2U));
        if ((Ina_Read16(shunt_reg, &raw_shunt) != HAL_OK) ||
            (Ina_Read16(bus_reg, &raw_bus) != HAL_OK))
        {
            s_ready = 0U;
            return HAL_ERROR;
        }
        sample->shunt_uv[channel] = ((int32_t)raw_shunt >> 3) * 40;
        sample->bus_mv[channel] = ((int32_t)raw_bus >> 3) * 8;
        sample->current_ma[channel] = sample->shunt_uv[channel] / INA3221_SHUNT_MILLIOHM;
    }
    return HAL_OK;
}

uint8_t Ina3221_IsReady(void)
{
    return s_ready;
}
