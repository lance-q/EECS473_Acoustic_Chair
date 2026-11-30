#ifndef TRANSDUCER_CONFIG_H
#define TRANSDUCER_CONFIG_H

/* TODO: Change only this macro when changing the number of independently
 * driven outputs. Rebuild after changing it. Each MCP4728 provides four outputs;
 * additional chips must be wired to I2C1 (PA9=SCL, PA10=SDA) at addresses
 * 0x61, 0x62, ... 0x67.
 * All chips share the LDAC signal. The first chip remains at 0x60. */
#ifndef TRANSDUCER_COUNT
#define TRANSDUCER_COUNT 4U
#endif

#if (TRANSDUCER_COUNT < 1U) || (TRANSDUCER_COUNT > 32U)
#error "TRANSDUCER_COUNT must be 1..32 for this MCP4728 I2C bus"
#endif

#define TRANSDUCER_DAC_COUNT ((TRANSDUCER_COUNT + 3U) / 4U)
/* Reserve 250 us per chip, rounding the chip count up to a power of two.
 * These rates divide the 1 MHz timer tick exactly. One chip keeps the working
 * version's 4000 Hz sampling and 500 Hz frequency limit without any change. */
#define TRANSDUCER_TRANSFER_SLOTS \
  ((TRANSDUCER_DAC_COUNT <= 1U) ? 1U : \
   (TRANSDUCER_DAC_COUNT <= 2U) ? 2U : \
   (TRANSDUCER_DAC_COUNT <= 4U) ? 4U : 8U)
#define TRANSDUCER_SAMPLE_RATE_HZ (4000U / TRANSDUCER_TRANSFER_SLOTS)
#define TRANSDUCER_SAMPLE_PERIOD_TICKS (1000000U / TRANSDUCER_SAMPLE_RATE_HZ)
#define TRANSDUCER_MAX_FREQUENCY_HZ \
  ((TRANSDUCER_SAMPLE_RATE_HZ / 4U < 500U) ? TRANSDUCER_SAMPLE_RATE_HZ / 4U : 500U)

#define LAPTOP_BAUD_RATE 115200U

/* Laptop link selection. Both can be on at once: commands are accepted from
 * either link and every reply / FSR frame is sent on every enabled link.
 *   LAPTOP_LINK_UART: USART2 (PA2/PA3) via the CP2102N on J7, or an external
 *                     USB-UART adapter. The blocking UART send of each FSR frame
 *                     takes ~6 ms; set to 0 when only USB is used.
 *   LAPTOP_LINK_USB:  USB CDC virtual COM port on the flash connector J4. */
#ifndef LAPTOP_LINK_UART
#define LAPTOP_LINK_UART 0
#endif
#ifndef LAPTOP_LINK_USB
#define LAPTOP_LINK_USB 1
#endif
#if (LAPTOP_LINK_UART == 0) && (LAPTOP_LINK_USB == 0)
#error "Enable at least one laptop link"
#endif

/* Fade the complete DAC signal (DC bias and sine) on start/stop.
 * Start time also smooths amplitude updates. Set either time to 0 to disable
 * that fade. Tune these values and rebuild if a longer transition is needed. */
#ifndef TRANSDUCER_SOFT_START_MS
#define TRANSDUCER_SOFT_START_MS 50U
#endif
#ifndef TRANSDUCER_SOFT_STOP_MS
#define TRANSDUCER_SOFT_STOP_MS 50U
#endif
#if (TRANSDUCER_SOFT_START_MS > 1000U) || (TRANSDUCER_SOFT_STOP_MS > 1000U)
#error "Soft-start/stop times must be 0..1000 milliseconds"
#endif

#endif /* TRANSDUCER_CONFIG_H */
