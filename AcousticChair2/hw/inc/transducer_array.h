#ifndef TRANSDUCER_ARRAY_H
#define TRANSDUCER_ARRAY_H

#include "stm32l4xx_hal.h"
#include "transducer_config.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==================================================================================
   Transducer array: sine drive for the vibration transducers through MCP4728 DACs
   ----------------------------------------------------------------------------------
   Hardware path:
     TIM6 update interrupt at TRANSDUCER_SAMPLE_RATE_HZ (4 kHz with one DAC chip;
       1 MHz timer tick, period TRANSDUCER_SAMPLE_PERIOD_TICKS)
     -> TransducerArray_TimerCallback(): one 12-bit sample per channel
     -> MCP4728 fast write over I2C1 DMA (PA9 = SCL, PA10 = SDA), one chip after another
     -> LDAC (PA6) pulse after the last chip: all outputs change together
     -> DAC outputs drive the transducer amplifiers.
   Channel n = DAC chip n/4 (I2C address 0x60 + n/4), output n%4 (A, B, C, D).
   DAC code of a sample: (2048 + amplitude * sin(phase)), clamped to 0..4095, times the
   soft-start / soft-stop gain, so the 2048 DC bias fades in and out with the sine.
   Unused outputs, and all outputs after the last playback, are written as 0.
   TIM6 runs only while something plays and stops after the final zero frame.

   Wiring (main.c):
     TransducerArray_Init(&hi2c1, &htim6, LDAC_GPIO_Port, LDAC_Pin);  // after MX_*_Init()
     HAL_TIM_PeriodElapsedCallback() -> TransducerArray_TimerCallback(htim);
     HAL_I2C_MasterTxCpltCallback()  -> TransducerArray_I2CTxCompleteCallback(hi2c);
     HAL_I2C_ErrorCallback()         -> TransducerArray_I2CErrorCallback(hi2c);
   ================================================================================== */

/*Hardware path:
     TIM6 update interrupt at TRANSDUCER_SAMPLE_RATE_HZ (4 kHz with one DAC chip;
       1 MHz timer tick, period TRANSDUCER_SAMPLE_PERIOD_TICKS)
     -> TransducerArray_TimerCallback(): one 12-bit sample per channel
     -> MCP4728 fast write over I2C1 DMA (PA9 = SCL, PA10 = SDA), one chip after another
     -> LDAC (PA6) pulse after the last chip: all outputs change together
     -> DAC outputs drive the transducer amplifiers.*/

#define TRANSDUCER_MAX_AMPLITUDE_CODE   2047U
#define TRANSDUCER_DEFAULT_AMPLITUDE    500U
#define TRANSDUCER_DURATION_CONTINUOUS     0U

typedef uint32_t TransducerChannel;
#define TRANSDUCER_CHANNEL_A 0U
#define TRANSDUCER_CHANNEL_B 1U
#define TRANSDUCER_CHANNEL_C 2U
#define TRANSDUCER_CHANNEL_D 3U
#define TRANSDUCER_CHANNEL_COUNT TRANSDUCER_COUNT

typedef struct
{
  uint32_t frequency_hz;
  uint32_t duration_ms;
  uint16_t amplitude;
} TransducerPlayConfig;

// Initialize every configured DAC to code zero and reset every channel OFF.
HAL_StatusTypeDef TransducerArray_Init(I2C_HandleTypeDef *hi2c,
                                       TIM_HandleTypeDef *sample_timer,
                                       GPIO_TypeDef *ldac_port,
                                       uint16_t ldac_pin);

// Play one channel at the default amplitude, using the configured soft start.
 
HAL_StatusTypeDef TransducerArray_Play(TransducerChannel channel,
                                       uint32_t frequency_hz,
                                       uint32_t duration_ms);

// Play with a caller-specified amplitude. 
HAL_StatusTypeDef TransducerArray_PlayWithAmplitude(TransducerChannel channel,
                                                    uint32_t frequency_hz,
                                                    uint32_t duration_ms,
                                                    uint16_t amplitude);

// Play a linear amplitude ramp, then stop. duration_ms must be nonzero.
HAL_StatusTypeDef TransducerArray_PlayAmplitudeRamp(TransducerChannel channel,
                                                    uint32_t frequency_hz,
                                                    uint32_t duration_ms,
                                                    uint16_t start_amplitude,
                                                    uint16_t end_amplitude);

// Play all channels together
HAL_StatusTypeDef TransducerArray_PlayTogether(
    const TransducerPlayConfig configs[TRANSDUCER_CHANNEL_COUNT],
    uint32_t channel_mask);

// Start only selected channels and stop unselected channels in one update.
HAL_StatusTypeDef TransducerArray_PlayOnly(
    const TransducerPlayConfig configs[TRANSDUCER_CHANNEL_COUNT],
    uint32_t channel_mask);

// Request a soft stop. 
void TransducerArray_Stop(TransducerChannel channel);

// Request a soft stop on every channel
void TransducerArray_StopAll(void);

// Report requested playback state. 
bool TransducerArray_IsPlaying(TransducerChannel channel);


// Change the sine amplitude of an output that is already playing.
HAL_StatusTypeDef TransducerArray_SetAmplitude(TransducerChannel channel,
                                               uint16_t amplitude,
                                               uint32_t ramp_ms);

// Test loop a sine wave on channel A only.
HAL_StatusTypeDef TransducerArray_TestChannelA(uint32_t frequency_hz,
                                               uint16_t amplitude);


#define RESPIRATION_ZONE_COUNT   4U
#define RESPIRATION_MAX_ZONE_MS  600000U
// Play A-B-C-D-C-B repeatedly, returning to A, one zone at a time.
HAL_StatusTypeDef respiration_loop(const TransducerPlayConfig configs[RESPIRATION_ZONE_COUNT],
                                   uint32_t cycles);

void Respiration_Poll(void);
void Respiration_Stop(void);

// Start a moving, overlapping vibration across all configured outputs.
HAL_StatusTypeDef Guide_Start(uint32_t frequency_hz, uint32_t percent,
                              uint32_t period_ms, uint32_t inhale_percent,
                              bool reverse, uint32_t phase_milli);

// Smoothly update the guide and renew its communication lease.
HAL_StatusTypeDef Guide_Update(uint32_t period_ms, uint32_t inhale_percent,
                               uint32_t percent, uint32_t phase_milli);

//Stop guidance with the existing soft release. No arguments or return value.
void Guide_Stop(void);
// Advance spatial envelopes and enforce the lease in main. No arguments or return value. 
void Guide_Poll(void);
// Return true only while guidance owns the array and its lease is valid. 
bool Guide_IsActive(void);


// Generate and send the next sample frame from the sample-timer ISR. 
void TransducerArray_TimerCallback(TIM_HandleTypeDef *htim);

// Finish a DAC update after the I2C DMA transfer completes. 
void TransducerArray_I2CTxCompleteCallback(I2C_HandleTypeDef *hi2c);

// Recover the DAC driver state after an I2C transfer error. 
void TransducerArray_I2CErrorCallback(I2C_HandleTypeDef *hi2c);

// Start the TIM6 sample interrupt (HAL_TIM_Base_Start_IT) unless it is already running.
HAL_StatusTypeDef TransducerArray_StartTimer(void);

#ifdef __cplusplus
}
#endif

#endif /* TRANSDUCER_ARRAY_H */
