#ifndef MCP4728_H
#define MCP4728_H

#include "stm32l4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif


/* 7-bit address of the first chip; full-scale 12-bit code. */
#define MCP4728_DEFAULT_ADDRESS 0x60U
#define MCP4728_MAX_CODE        4095U


typedef struct
{
  I2C_HandleTypeDef *hi2c;
  GPIO_TypeDef *ldac_port;
  uint16_t ldac_pin;
  uint8_t address;
  uint8_t tx_buffer[8]; // holds the 8-byte fast-write frame 
  volatile bool tx_busy; // while a DMA write is in flight
  volatile uint32_t error_count; // counts failed transfers
} MCP4728_HandleTypeDef; // One per chip 


HAL_StatusTypeDef MCP4728_Init(MCP4728_HandleTypeDef *dac,
                               I2C_HandleTypeDef *hi2c,
                               uint8_t address,
                               GPIO_TypeDef *ldac_port,
                               uint16_t ldac_pin);

// Start a non-blocking fast write of all four outputs (A, B, C and D despite the name) * by I2C DMA. 
HAL_StatusTypeDef MCP4728_WriteABC_DMA(MCP4728_HandleTypeDef *dac,
                                       uint16_t value_a,
                                       uint16_t value_b,
                                       uint16_t value_c,
                                       uint16_t value_d);

// true while a DMA write is in flight (until the completion or error callback). 
bool MCP4728_IsBusy(const MCP4728_HandleTypeDef *dac);

/* Call from HAL_I2C_MasterTxCpltCallback() (single chip): if hi2c is this chip's bus,
 * pulse LDAC so the outputs take the new codes, and clear tx_busy. Other buses are ignored. */
void MCP4728_TxCompleteCallback(MCP4728_HandleTypeDef *dac,
                                I2C_HandleTypeDef *hi2c);


// Finish a transfer in a multi-chip array, optionally pulsing shared LDAC.
void MCP4728_CompleteTransfer(MCP4728_HandleTypeDef *dac,
                              I2C_HandleTypeDef *hi2c,
                              bool latch_outputs);

/* Call from HAL_I2C_ErrorCallback(): if hi2c is this chip's bus, leave LDAC high (the
 * outputs keep their previous codes), clear tx_busy and count the error. */
void MCP4728_ErrorCallback(MCP4728_HandleTypeDef *dac,
                           I2C_HandleTypeDef *hi2c);

// Pulse the shared LDAC line low, then high: every chip on it copies its input registers to its outputs.  
void MCP4728_PulseLdac(const MCP4728_HandleTypeDef *dac);

#ifdef __cplusplus
}
#endif

#endif /* MCP4728_H */
