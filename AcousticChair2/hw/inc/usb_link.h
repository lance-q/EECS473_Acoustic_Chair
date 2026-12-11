#ifndef USB_LINK_H
#define USB_LINK_H

#include <stdbool.h>
#include <stdint.h>

// Queue bytes for the USB CDC (virtual COM port) link on the flash port (J4).
void UsbLink_Write(const uint8_t *data, uint32_t length);

//Start the next USB transfer when the previous one has finished.
void UsbLink_Poll(void);

// True once the host has enumerated and configured the CDC device. 
bool UsbLink_IsConnected(void);

// Messages dropped because the queue was full (host port closed or too slow). 
uint32_t UsbLink_DroppedCount(void);

#endif /* USB_LINK_H */
