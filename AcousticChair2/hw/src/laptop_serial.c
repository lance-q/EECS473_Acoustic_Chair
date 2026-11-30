#include "laptop_serial.h"
#include "laptop_commands.h"
#include "transducer_config.h"
#include "stm32l4xx_hal.h"
#if LAPTOP_LINK_USB
#include "usb_link.h"
#endif
#include <stdbool.h>
#include <stddef.h>

#define RX_CAPACITY 1024U
/* Bound incoming command lines. */
#define LINE_CAPACITY 640U

static volatile uint8_t rx_buffer[RX_CAPACITY];
static volatile uint32_t rx_head;
static volatile uint32_t rx_tail;
static volatile bool rx_fault;
static char line[LINE_CAPACITY];
static size_t line_length;
static bool discard_line;

/* Append received bytes to the command queue. Safe from any interrupt priority. */
static void QueueBytes(const uint8_t *data, uint32_t length)
{
  uint32_t interrupt_state = __get_PRIMASK();
  __disable_irq();
  for (uint32_t i = 0U; i < length; i++)
  {
    uint32_t next = (rx_head + 1U) % RX_CAPACITY;
    if (next == rx_tail)
    {
      rx_fault = true;
      break;
    }
    rx_buffer[rx_head] = data[i];
    rx_head = next;
  }
  if (interrupt_state == 0U) __enable_irq();
}

/* LaptopSerial_ReceiveBytes():
 * See laptop_serial.h for purpose, arguments, and return value. */
void LaptopSerial_ReceiveBytes(const uint8_t *data, uint32_t length)
{
  if ((data != NULL) && (length != 0U)) QueueBytes(data, length);
}

/* LaptopSerial_Init():
 * See laptop_serial.h for purpose, arguments, and return value. */
void LaptopSerial_Init(void)
{
  LaptopCommands_Init();
  rx_head = 0U;
  rx_tail = 0U;
  rx_fault = false;
  line_length = 0U;
  discard_line = false;
#if LAPTOP_LINK_UART
  __HAL_RCC_USART2_CLK_ENABLE();
  /* Preserve the CubeMX pin swap through the peripheral reset below. */
  const uint32_t pin_swap = READ_BIT(USART2->CR2, USART_CR2_SWAP);
  __HAL_RCC_USART2_FORCE_RESET();
  __HAL_RCC_USART2_RELEASE_RESET();
  SET_BIT(USART2->CR2, pin_swap);
  CLEAR_BIT(RCC->CCIPR, RCC_CCIPR_USART2SEL); /* USART clock = APB1 clock. */
  USART2->BRR = (HAL_RCC_GetPCLK1Freq() + LAPTOP_BAUD_RATE / 2U) / LAPTOP_BAUD_RATE;
  USART2->CR1 = USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE | USART_CR1_UE;
  HAL_NVIC_SetPriority(USART2_IRQn, 3U, 0U);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
#endif
}

/* LaptopSerial_IRQHandler():
 * See laptop_serial.h for purpose, arguments, and return value. */
void LaptopSerial_IRQHandler(void)
{
  uint32_t flags = USART2->ISR;
  if ((flags & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) != 0U)
  {
    USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    rx_fault = true;
  }
  if ((flags & USART_ISR_RXNE) != 0U)
  {
    uint8_t byte = (uint8_t)USART2->RDR;
    QueueBytes(&byte, 1U);
  }
}

/**
 * @brief Send a response over USART2 while allowing receive interrupts to continue.
 *
 * @param reply Non-NULL NUL-terminated response; include a newline when sending a complete
 *   line.
 * @return None (void).
 * @note Call from main context. Waits at most 20 ms per byte; timeout drops the remaining response.
 * @note No status is returned, so a partial transmission is not reported to the caller.
 */
static void SendReply(const char *reply)
{
#if LAPTOP_LINK_USB
  size_t length = 0U;
  while (reply[length] != '\0') length++;
  UsbLink_Write((const uint8_t *)reply, (uint32_t)length);
#endif
#if LAPTOP_LINK_UART
  while (*reply != '\0')
  {
    uint32_t started = HAL_GetTick();
    while ((USART2->ISR & USART_ISR_TXE) == 0U)
      if ((HAL_GetTick() - started) >= 20U) return;
    USART2->TDR = (uint8_t)*reply++;
  }
#endif
}

/* LaptopSerial_Poll():
 * See laptop_serial.h for purpose, arguments, and return value. */
void LaptopSerial_Poll(void)
{
#if LAPTOP_LINK_USB
  UsbLink_Poll();
#endif
  /* Bound work per call so main can also perform other application tasks. */
  for (uint32_t i = 0U; i < RX_CAPACITY; i++)
  {
    uint8_t byte;
    uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    if (rx_fault)
    {
      rx_tail = rx_head;
      rx_fault = false;
      discard_line = true;
      line_length = 0U;
    }
    if (rx_tail == rx_head)
    {
      if (interrupt_state == 0U) __enable_irq();
      break;
    }
    byte = rx_buffer[rx_tail];
    rx_tail = (rx_tail + 1U) % RX_CAPACITY;
    if (interrupt_state == 0U) __enable_irq();

    if ((byte == '\r') || (byte == '\n'))
    {
      if (discard_line) SendReply("ERR input\n");
      else if (line_length != 0U)
      {
        char reply[96];
        line[line_length] = '\0';
        LaptopCommands_Execute(line, reply, sizeof(reply));
        SendReply(reply);
      }
      discard_line = false;
      line_length = 0U;
    }
    else if (!discard_line)
    {
      if ((line_length >= LINE_CAPACITY - 1U) ||
          ((byte < 32U) && (byte != '\t')) || (byte > 126U))
      {
        discard_line = true;
        line_length = 0U;
      }
      else line[line_length++] = (char)byte;
    }
  }
}
