/*
 * Minimal blink test for STM32L432KC. No HAL, no CubeMX, no startup file needed.
 * Runs on the reset clock (MSI 4 MHz) and toggles one GPIO about once per second.
 *
 * Change LED_PORT / LED_PIN below to match the LED on your board, then rebuild.
 * Default: PB3 (the GPIO output already used in the main project, also LD3 on a
 * Nucleo-L432KC).
 */
#include <stdint.h>

#define REG(addr) (*(volatile uint32_t *)(addr))

/* ---- Pick the LED pin here ------------------------------------------------ */
#define LED_PORT_BASE  GPIOB_BASE   /* GPIOA_BASE or GPIOB_BASE */
#define LED_PORT_EN    (1U << 1)    /* RCC AHB2ENR: bit 0 = GPIOA, bit 1 = GPIOB */
#define LED_PIN        3U           /* 0..15 */
#define HALF_PERIOD_MS 500U

/* ---- STM32L432 registers -------------------------------------------------- */
#define RCC_BASE       0x40021000U
#define RCC_AHB2ENR    REG(RCC_BASE + 0x4CU)
#define GPIOA_BASE     0x48000000U
#define GPIOB_BASE     0x48000400U
#define GPIO_MODER     REG(LED_PORT_BASE + 0x00U)
#define GPIO_OTYPER    REG(LED_PORT_BASE + 0x04U)
#define GPIO_BSRR      REG(LED_PORT_BASE + 0x18U)
#define GPIO_ODR       REG(LED_PORT_BASE + 0x14U)

#define CPU_HZ         4000000U  /* MSI default after reset */

static void delay_ms(uint32_t ms)
{
  /* About 4 CPU cycles per loop iteration at -O1. Accuracy is not important. */
  for (volatile uint32_t i = 0; i < ms * (CPU_HZ / 4000U); i++) { }
}

void Reset_Handler(void)
{
  RCC_AHB2ENR |= LED_PORT_EN;
  (void)RCC_AHB2ENR;                                    /* let the clock settle */

  GPIO_MODER = (GPIO_MODER & ~(3U << (LED_PIN * 2U))) | (1U << (LED_PIN * 2U));
  GPIO_OTYPER &= ~(1U << LED_PIN);                      /* push-pull */

  for (;;)
  {
    if (GPIO_ODR & (1U << LED_PIN)) GPIO_BSRR = 1U << (LED_PIN + 16U);
    else                            GPIO_BSRR = 1U << LED_PIN;
    delay_ms(HALF_PERIOD_MS);
  }
}

void Default_Handler(void)
{
  for (;;) { }
}

/* Initial stack pointer = end of SRAM1 (48 KB), then reset and fault vectors. */
__attribute__((section(".isr_vector"), used))
static const void *const vectors[] =
{
  (void *)0x2000C000U,
  Reset_Handler,
  Default_Handler,  /* NMI */
  Default_Handler,  /* HardFault */
  Default_Handler,  /* MemManage */
  Default_Handler,  /* BusFault */
  Default_Handler,  /* UsageFault */
};
