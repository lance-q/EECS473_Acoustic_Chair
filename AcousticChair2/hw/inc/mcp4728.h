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

/**
 * @brief Initialize one MCP4728 driver, check its presence, and write zero to outputs A-D.
 *
 * @param dac Non-NULL persistent driver state to initialize.
 * @param hi2c Non-NULL handle for an initialized I2C bus.
 * @param address Unshifted 7-bit device address; this array uses 0x60 through 0x67.
 * @param ldac_port Non-NULL GPIO port for an initialized LDAC output.
 * @param ldac_pin HAL GPIO pin mask for the LDAC output.
 * @return HAL_OK on success; HAL_ERROR for invalid pointers/address; otherwise the HAL readiness
 *   or write status.
 * @note Blocks for device readiness and the initial write; call before DMA playback starts.
 * @note The handle and peripheral pointers must remain valid until all transfers finish.
 */
HAL_StatusTypeDef MCP4728_Init(MCP4728_HandleTypeDef *dac,
                               I2C_HandleTypeDef *hi2c,
                               uint8_t address,
                               GPIO_TypeDef *ldac_port,
                               uint16_t ldac_pin);

/**
 * @brief Queue one four-output sample frame without blocking for transfer completion.
 *
 * @param dac Initialized, persistent driver state.
 * @param values Non-NULL array of four DAC codes for A, B, C, D; each must be
 *   0..MCP4728_MAX_CODE.
 * @return HAL_OK if DMA started; HAL_BUSY if this DAC has a pending transfer; HAL_ERROR for
 *   invalid inputs; otherwise the HAL DMA-start status.
 * @note Values are copied into the driver buffer before returning; HAL_OK does not mean the
 *   outputs have updated.
 * @note Complete the transfer through the driver/array callbacks to latch outputs and clear the
 *   busy state.
 */
HAL_StatusTypeDef MCP4728_WriteFrame_DMA(MCP4728_HandleTypeDef *dac,
                                         const uint16_t values[4]);

/**
 * @brief Queue values for all four physical outputs A-D (legacy function name).
 *
 * @param dac Initialized, persistent driver state.
 * @param value_a Output A DAC code, from 0 to MCP4728_MAX_CODE.
 * @param value_b Output B DAC code, from 0 to MCP4728_MAX_CODE.
 * @param value_c Output C DAC code, from 0 to MCP4728_MAX_CODE.
 * @param value_d Output D DAC code, from 0 to MCP4728_MAX_CODE.
 * @return HAL_OK if DMA started; HAL_BUSY if this DAC is busy; HAL_ERROR for invalid inputs;
 *   otherwise the HAL DMA-start status.
 * @note Despite the ABC name, output D is included. LDAC stays high until a completion callback
 *   latches the frame.
 */
HAL_StatusTypeDef MCP4728_WriteABC_DMA(MCP4728_HandleTypeDef *dac,
                                       uint16_t value_a,
                                       uint16_t value_b,
                                       uint16_t value_c,
                                       uint16_t value_d);

/**
 * @brief Check whether the driver is waiting for an I2C transfer to finish.
 *
 * @param dac Driver state to inspect; may be NULL.
 * @return true if the driver is busy; false if idle or dac is NULL.
 */
bool MCP4728_IsBusy(const MCP4728_HandleTypeDef *dac);

/**
 * @brief Finish a single-DAC transfer, latch its outputs, and clear its busy flag.
 *
 * @param dac Driver state associated with the completed transfer.
 * @param hi2c I2C bus whose HAL completion callback is being handled.
 * @return None (void).
 * @note NULL driver state and unrelated buses are ignored.
 * @note For multiple chips sharing LDAC, use MCP4728_CompleteTransfer() and latch only
 *   the final chip.
 */
void MCP4728_TxCompleteCallback(MCP4728_HandleTypeDef *dac,
                                I2C_HandleTypeDef *hi2c);

/**
 * @brief Release a completed DMA transfer and optionally latch all outputs sharing LDAC.
 *
 * @param dac Driver state associated with the completed transfer.
 * @param hi2c I2C bus whose transfer has completed.
 * @param latch_outputs true to pulse LDAC now; false to keep samples staged until the final
 *   chip finishes.
 * @return None (void).
 * @note Call only after transfer completion. NULL driver state and unrelated buses are ignored.
 */
void MCP4728_CompleteTransfer(MCP4728_HandleTypeDef *dac,
                              I2C_HandleTypeDef *hi2c,
                              bool latch_outputs);

/**
 * @brief Handle an I2C error by holding LDAC high, clearing busy, and counting the error.
 *
 * @param dac Driver state associated with the failed transfer.
 * @param hi2c I2C bus whose HAL error callback is being handled.
 * @return None (void).
 * @note NULL driver state and unrelated buses are ignored; no retry or output-zeroing occurs here.
 */
void MCP4728_ErrorCallback(MCP4728_HandleTypeDef *dac,
                           I2C_HandleTypeDef *hi2c);

#ifdef __cplusplus
}
#endif

#endif /* MCP4728_H */
