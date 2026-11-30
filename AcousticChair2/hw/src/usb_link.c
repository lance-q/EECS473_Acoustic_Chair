#include "usb_link.h"
#include "usbd_cdc_if.h"
#include "usbd_def.h"
#include <string.h>

/* Power of two so wrap-around is a mask. Holds about 60 FSR frames. */
#define USB_LINK_TX_CAPACITY 4096U
/* One USB transfer; the CDC class splits it into 64-byte packets and adds a ZLP. */
#define USB_LINK_PACKET_SIZE 512U

extern USBD_HandleTypeDef hUsbDeviceFS;

static uint8_t tx_ring[USB_LINK_TX_CAPACITY];
static uint32_t tx_head; /* write index, main context */
static uint32_t tx_tail; /* read index, main context */
static uint8_t tx_packet[USB_LINK_PACKET_SIZE]; /* must stay valid until the transfer ends */
static uint32_t dropped;

bool UsbLink_IsConnected(void)
{
  return (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) &&
         (hUsbDeviceFS.pClassData != NULL);
}

uint32_t UsbLink_DroppedCount(void)
{
  return dropped;
}

static uint32_t Used(void)
{
  return tx_head - tx_tail;
}

void UsbLink_Write(const uint8_t *data, uint32_t length)
{
  if ((data == NULL) || (length == 0U)) return;
  if (!UsbLink_IsConnected())
  {
    tx_head = tx_tail; /* discard stale data from an earlier connection */
    return;
  }
  if (length > (USB_LINK_TX_CAPACITY - Used()))
  {
    dropped++;
    return;
  }
  for (uint32_t i = 0U; i < length; i++)
  {
    tx_ring[(tx_head + i) & (USB_LINK_TX_CAPACITY - 1U)] = data[i];
  }
  tx_head += length;
  UsbLink_Poll();
}

void UsbLink_Poll(void)
{
  USBD_CDC_HandleTypeDef *hcdc;
  uint32_t count;

  if (!UsbLink_IsConnected())
  {
    tx_tail = tx_head;
    return;
  }
  hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
  if ((hcdc->TxState != 0U) || (Used() == 0U)) return;

  count = Used();
  if (count > USB_LINK_PACKET_SIZE) count = USB_LINK_PACKET_SIZE;
  for (uint32_t i = 0U; i < count; i++)
  {
    tx_packet[i] = tx_ring[(tx_tail + i) & (USB_LINK_TX_CAPACITY - 1U)];
  }
  if (CDC_Transmit_FS(tx_packet, (uint16_t)count) == USBD_OK)
  {
    tx_tail += count;
  }
}
