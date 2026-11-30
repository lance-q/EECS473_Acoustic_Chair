#ifndef USB_LINK_H
#define USB_LINK_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Queue bytes for the USB CDC (virtual COM port) link on the flash port (J4).
 *
 * @param data   Bytes to send; copied before returning.
 * @param length Number of bytes.
 * @note Main context only. Never blocks. A message that does not fit in the free
 *   space is dropped whole, so binary FSR frames are never split. Nothing is queued
 *   while the host has not configured the device.
 */
void UsbLink_Write(const uint8_t *data, uint32_t length);

/**
 * @brief Start the next USB transfer when the previous one has finished.
 * @note Call often from the main loop (LaptopSerial_Poll() does this).
 */
void UsbLink_Poll(void);

/** @brief True once the host has enumerated and configured the CDC device. */
bool UsbLink_IsConnected(void);

/** @brief Messages dropped because the queue was full (host port closed or too slow). */
uint32_t UsbLink_DroppedCount(void);

#endif /* USB_LINK_H */
