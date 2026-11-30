#ifndef LAPTOP_SERIAL_H
#define LAPTOP_SERIAL_H

#include <stdint.h>

/**
 * @brief Configure the USART2 laptop connection and reset receive buffers and stored settings.
 *
 * @par Arguments
 * None.
 * @return None (void).
 * @note Call once after CubeMX initializes USART2, before polling.
 * @note Uses LAPTOP_BAUD_RATE, 8 data bits, no parity, one stop bit, and no flow control.
 * @note Preserves the configured TX/RX swap. The transducer PCB uses PA2 RX / PA3 TX.
 */
void LaptopSerial_Init(void);

/**
 * @brief Read queued serial bytes, execute complete command lines, and send replies.
 *
 * @par Arguments
 * None.
 * @return None (void).
 * @note Call often from main; do not call from an interrupt handler.
 * @note Consumes at most RX_CAPACITY bytes per call. CR, LF, and CRLF terminate lines.
 * @note Damaged or overlong input is discarded through the next terminator; replies can briefly
 *   block on TX.
 */
void LaptopSerial_Poll(void);

/**
 * @brief Queue received USART2 bytes and record serial errors without executing commands.
 *
 * @par Arguments
 * None.
 * @return None (void).
 * @note Forward USART2_IRQHandler() here. Runs in interrupt context.
 * @note Polling later handles command parsing and replies; receive overflow marks the input as
 *   damaged.
 */
void LaptopSerial_IRQHandler(void);
/**
 * @brief Queue bytes received from another link (USB CDC) for command parsing.
 *
 * @param data Received bytes.
 * @param length Number of bytes.
 * @note Interrupt-safe; call from CDC_Receive_FS(). Commands still execute in
 *   LaptopSerial_Poll().
 */
void LaptopSerial_ReceiveBytes(const uint8_t *data, uint32_t length);

#endif
