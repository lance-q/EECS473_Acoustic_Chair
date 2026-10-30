#include "mcp4728.h"

#define MCP4728_I2C_TIMEOUT_MS 10U

/**
 * @brief Pulse LDAC low then high to apply staged samples to the analog outputs.
 *
 * @param dac Non-NULL initialized driver containing the LDAC port and pin.
 * @return None (void).
 * @note All chips wired to this LDAC signal latch their staged samples together.
 */
static void MCP4728_PulseLdac(const MCP4728_HandleTypeDef *dac)
{
  HAL_GPIO_WritePin(dac->ldac_port, dac->ldac_pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(dac->ldac_port, dac->ldac_pin, GPIO_PIN_SET);
}

/**
 * @brief Encode one 12-bit DAC code into the two-byte fast-write representation.
 *
 * @param buffer Writable destination with room for two bytes.
 * @param value DAC code, from 0 to MCP4728_MAX_CODE; caller validates the range.
 * @return None (void).
 * @note High data bits go first; power-down bits remain zero. No I2C transfer occurs here.
 */
static void MCP4728_EncodeFastWrite(uint8_t *buffer, uint16_t value)
{
  buffer[0] = (uint8_t)((value >> 8) & 0x0FU);
  buffer[1] = (uint8_t)(value & 0xFFU);
}

/* MCP4728_Init():
 * See mcp4728.h for purpose, arguments, and return value. */
HAL_StatusTypeDef MCP4728_Init(MCP4728_HandleTypeDef *dac,
                               I2C_HandleTypeDef *hi2c,
                               uint8_t address,
                               GPIO_TypeDef *ldac_port,
                               uint16_t ldac_pin)
{
  uint8_t zero_all_channels[8] = {0};
  HAL_StatusTypeDef status;

  if ((dac == NULL) || (hi2c == NULL) || (ldac_port == NULL) ||
      (address > 0x7FU))
  {
    return HAL_ERROR;
  }

  dac->hi2c = hi2c;
  dac->ldac_port = ldac_port;
  dac->ldac_pin = ldac_pin;
  dac->address = address;
  dac->tx_busy = false;
  dac->error_count = 0U;

  HAL_GPIO_WritePin(dac->ldac_port, dac->ldac_pin, GPIO_PIN_SET);

  status = HAL_I2C_IsDeviceReady(dac->hi2c,
                                 (uint16_t)(dac->address << 1),
                                 3U,
                                 MCP4728_I2C_TIMEOUT_MS);
  if (status != HAL_OK)
  {
    return status;
  }

  /* Clear every physical output, including any unused transducer channels. */
  status = HAL_I2C_Master_Transmit(dac->hi2c,
                                   (uint16_t)(dac->address << 1),
                                   zero_all_channels,
                                   sizeof(zero_all_channels),
                                   MCP4728_I2C_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    MCP4728_PulseLdac(dac);
  }

  return status;
}

/* MCP4728_WriteABC_DMA():
 * See mcp4728.h for purpose, arguments, and return value. */
HAL_StatusTypeDef MCP4728_WriteABC_DMA(MCP4728_HandleTypeDef *dac,
                                       uint16_t value_a,
                                       uint16_t value_b,
                                       uint16_t value_c,
                                       uint16_t value_d)
{
  HAL_StatusTypeDef status;

  if ((dac == NULL) || (dac->hi2c == NULL) ||
      (value_a > MCP4728_MAX_CODE) ||
      (value_b > MCP4728_MAX_CODE) ||
      (value_c > MCP4728_MAX_CODE) ||
      (value_d > MCP4728_MAX_CODE))
  {
    return HAL_ERROR;
  }

  if (dac->tx_busy)
  {
    return HAL_BUSY;
  }

  MCP4728_EncodeFastWrite(&dac->tx_buffer[0], value_a);
  MCP4728_EncodeFastWrite(&dac->tx_buffer[2], value_b);
  MCP4728_EncodeFastWrite(&dac->tx_buffer[4], value_c);
  MCP4728_EncodeFastWrite(&dac->tx_buffer[6], value_d);

  HAL_GPIO_WritePin(dac->ldac_port, dac->ldac_pin, GPIO_PIN_SET);
  dac->tx_busy = true;

  status = HAL_I2C_Master_Transmit_DMA(dac->hi2c,
                                       (uint16_t)(dac->address << 1),
                                       dac->tx_buffer,
                                       sizeof(dac->tx_buffer));
  if (status != HAL_OK)
  {
    dac->tx_busy = false;
    dac->error_count++;
  }

  return status;
}

/* MCP4728_IsBusy():
 * See mcp4728.h for purpose, arguments, and return value. */
bool MCP4728_IsBusy(const MCP4728_HandleTypeDef *dac)
{
  return (dac != NULL) && dac->tx_busy;
}

/* MCP4728_TxCompleteCallback():
 * See mcp4728.h for purpose, arguments, and return value. */
void MCP4728_TxCompleteCallback(MCP4728_HandleTypeDef *dac,
                                I2C_HandleTypeDef *hi2c)
{
  MCP4728_CompleteTransfer(dac, hi2c, true);
}

/* MCP4728_CompleteTransfer():
 * See mcp4728.h for purpose, arguments, and return value. */
void MCP4728_CompleteTransfer(MCP4728_HandleTypeDef *dac,
                              I2C_HandleTypeDef *hi2c,
                              bool latch_outputs)
{
  if ((dac == NULL) || (hi2c != dac->hi2c))
  {
    return;
  }

  if (latch_outputs) MCP4728_PulseLdac(dac);
  dac->tx_busy = false;
}

/* MCP4728_ErrorCallback():
 * See mcp4728.h for purpose, arguments, and return value. */
void MCP4728_ErrorCallback(MCP4728_HandleTypeDef *dac,
                           I2C_HandleTypeDef *hi2c)
{
  if ((dac == NULL) || (hi2c != dac->hi2c))
  {
    return;
  }

  HAL_GPIO_WritePin(dac->ldac_port, dac->ldac_pin, GPIO_PIN_SET);
  dac->tx_busy = false;
  dac->error_count++;
}

/* MCP4728_WriteFrame_DMA():
 * See mcp4728.h for purpose, arguments, and return value. */
HAL_StatusTypeDef MCP4728_WriteFrame_DMA(MCP4728_HandleTypeDef *dac,
                                         const uint16_t values[4])
{
  if (values == NULL) return HAL_ERROR;
  return MCP4728_WriteABC_DMA(dac, values[0], values[1], values[2], values[3]);
}
