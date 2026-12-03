#include "ina219.h"

static HAL_StatusTypeDef INA219_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint16_t value)
{
    uint8_t data[2];
    data[0] = (uint8_t)((value >> 8) & 0xFF); // MSB prima
    data[1] = (uint8_t)(value & 0xFF);        // LSB dopo
    return HAL_I2C_Mem_Write(hi2c, INA219_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, data, 2, 10);
}

static uint16_t INA219_ReadReg(I2C_HandleTypeDef *hi2c, uint8_t reg)
{
    uint8_t data[2] = {0, 0};
    if (HAL_I2C_Mem_Read(hi2c, INA219_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, data, 2, 10) != HAL_OK)
    {
        return 0;
    }
    return ((uint16_t)data[0] << 8) | data[1];
}

uint8_t INA219_IsConnected(I2C_HandleTypeDef *hi2c)
{
    return (HAL_I2C_IsDeviceReady(hi2c, INA219_I2C_ADDR, 2, 10) == HAL_OK) ? 1 : 0;
}

uint8_t INA219_Init(I2C_HandleTypeDef *hi2c)
{
    if (!INA219_IsConnected(hi2c))
    {
        return 0;
    }

    if (INA219_WriteReg(hi2c, INA219_REG_CALIBRATION, INA219_CALIB_01OHM) != HAL_OK)
    {
        return 0;
    }

    if (INA219_WriteReg(hi2c, INA219_REG_CONFIG, INA219_CONFIG_DEFAULT) != HAL_OK)
    {
        return 0;
    }

    return 1;
}

uint16_t INA219_GetBusVoltage_mV(I2C_HandleTypeDef *hi2c)
{
    uint16_t raw = INA219_ReadReg(hi2c, INA219_REG_BUSVOLTAGE);
    // I 3 bit meno significativi sono flag di stato; 1 LSB = 4 mV
    return (raw >> 3) * 4;
}

int16_t INA219_GetCurrent_mA(I2C_HandleTypeDef *hi2c)
{
    // Riscrive la calibrazione per sicurezza in caso di micro-reset del sensore
    INA219_WriteReg(hi2c, INA219_REG_CALIBRATION, INA219_CALIB_01OHM);
    int16_t raw = (int16_t)INA219_ReadReg(hi2c, INA219_REG_CURRENT);
    // Con calibrazione 4096 su shunt 0.1 Ohm, 1 LSB = 0.1 mA
    return raw / 10;
}

void INA219_ReadAll(I2C_HandleTypeDef *hi2c, uint16_t *voltage_mv, int16_t *current_ma)
{
    *voltage_mv = INA219_GetBusVoltage_mV(hi2c);
    *current_ma = INA219_GetCurrent_mA(hi2c);
}
