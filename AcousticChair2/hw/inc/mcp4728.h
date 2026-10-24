#ifndef MCP4728_H
#define MCP4728_H

#include "stm32l4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MCP4728_DEFAULT_ADDRESS 0x60U
#define MCP4728_MAX_CODE        4095U

typedef struct
{
  I2C_HandleTypeDef *hi2c;
  GPIO_TypeDef *ldac_port;
  uint16_t ldac_pin;
  uint8_t address;
  uint8_t tx_buffer[8];
  volatile bool tx_busy;
  volatile uint32_t error_count;
} MCP4728_HandleTypeDef;

HAL_StatusTypeDef MCP4728_Init(MCP4728_HandleTypeDef *dac,
                               I2C_HandleTypeDef *hi2c,
                               uint8_t address,
                               GPIO_TypeDef *ldac_port,
                               uint16_t ldac_pin);

HAL_StatusTypeDef MCP4728_WriteABC_DMA(MCP4728_HandleTypeDef *dac,
                                       uint16_t value_a,
                                       uint16_t value_b,
                                       uint16_t value_c,
                                       uint16_t value_d);

bool MCP4728_IsBusy(const MCP4728_HandleTypeDef *dac);

void MCP4728_TxCompleteCallback(MCP4728_HandleTypeDef *dac,
                                I2C_HandleTypeDef *hi2c);

void MCP4728_ErrorCallback(MCP4728_HandleTypeDef *dac,
                           I2C_HandleTypeDef *hi2c);

#ifdef __cplusplus
}
#endif

#endif /* MCP4728_H */
