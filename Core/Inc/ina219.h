#ifndef INC_INA219_H_
#define INC_INA219_H_

#include "stm32f4xx_hal.h"
#include <stdint.h>

// Indirizzo I2C standard INA219 (A0=GND, A1=GND -> 0x40 << 1)
#define INA219_I2C_ADDR         (0x40 << 1)

// Registri interni INA219
#define INA219_REG_CONFIG       0x00
#define INA219_REG_SHUNTVOLTAGE 0x01
#define INA219_REG_BUSVOLTAGE   0x02
#define INA219_REG_POWER        0x03
#define INA219_REG_CURRENT      0x04
#define INA219_REG_CALIBRATION  0x05


// Configurazione: 32V range, PGA /8 (320mV), ADC 12-bit senza media (1.06ms), modo continuo
//#define INA219_CONFIG_DEFAULT   0x399F
// forse questo
#define INA219_CONFIG_DEFAULT   0x39EF
// Calibrazione per resistore shunt standard da 0.1 Ohm (risoluzione 0.1 mA, fondo scala 3.2 A)
#define INA219_CALIB_01OHM      4096

uint8_t  INA219_IsConnected(I2C_HandleTypeDef *hi2c);
uint8_t  INA219_Init(I2C_HandleTypeDef *hi2c);
uint16_t INA219_GetBusVoltage_mV(I2C_HandleTypeDef *hi2c);
int16_t  INA219_GetCurrent_mA(I2C_HandleTypeDef *hi2c);
void     INA219_ReadAll(I2C_HandleTypeDef *hi2c, uint16_t *voltage_mv, int16_t *current_ma);

#endif /* INC_INA219_H_ */
