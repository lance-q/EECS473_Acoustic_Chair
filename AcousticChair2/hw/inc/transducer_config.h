#ifndef TRANSDUCER_CONFIG_H
#define TRANSDUCER_CONFIG_H

/* Change only this number to select how many wired transducers to use.
 * Each MCP4728 drives four channels; chips must have consecutive addresses
 * starting at 0x60 and share I2C1 and LDAC. This bus supports 1..32 outputs. */
#ifndef TRANSDUCER_COUNT
/* TODO: When the transducer count changes, set this value to the number of
 * independently driven DAC outputs (1..32), then rebuild and flash.
 * This is the only required firmware edit for a count change; array sizes,
 * channel validation, DAC selection, and sample timing update automatically. */
#define TRANSDUCER_COUNT 4U
#endif

#if (TRANSDUCER_COUNT < 1U) || (TRANSDUCER_COUNT > 32U)
#error "TRANSDUCER_COUNT must be between 1 and 32 on this I2C bus"
#endif

/* TODO: When the count requires more DAC chips, connect enough MCP4728s with
 * consecutive addresses from 0x60 and shared I2C/LDAC wiring. This is a hardware
 * change; the DAC count formula below needs no edit. Check the resulting
 * frequency limit against the laptop's requested frequencies. */
#define TRANSDUCER_DAC_COUNT ((TRANSDUCER_COUNT + 3U) / 4U)
/* Allow one 250 us transfer slot per DAC on the existing 400 kHz I2C bus.
 * TIM6 uses a 1 MHz tick. Larger arrays trade waveform rate for more outputs. */
#define TRANSDUCER_SAMPLE_PERIOD_TICKS (250U * TRANSDUCER_DAC_COUNT)
#define TRANSDUCER_SAMPLE_RATE_HZ (1000000U / TRANSDUCER_SAMPLE_PERIOD_TICKS)
#define TRANSDUCER_MAX_FREQUENCY_HZ \
  ((TRANSDUCER_SAMPLE_RATE_HZ / 4U < 500U) ? TRANSDUCER_SAMPLE_RATE_HZ / 4U : 500U)
#define LAPTOP_BAUD_RATE 115200U

#endif /* TRANSDUCER_CONFIG_H */
