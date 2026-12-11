#ifndef LAPTOP_SERIAL_H
#define LAPTOP_SERIAL_H

#include <stdint.h>


// Configure the USART2 laptop connection and reset receive buffers and stored settings.
void LaptopSerial_Init(void);


// Read queued serial bytes, execute complete command lines, and send replies.
void LaptopSerial_Poll(void);


// Queue received USART2 bytes and record serial errors without executing commands.
void LaptopSerial_IRQHandler(void);

//Queue bytes received from another link (USB CDC) for command parsing.
void LaptopSerial_ReceiveBytes(const uint8_t *data, uint32_t length);

#endif
