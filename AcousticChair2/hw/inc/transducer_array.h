#ifndef TRANSDUCER_ARRAY_H
#define TRANSDUCER_ARRAY_H

#include "stm32l4xx_hal.h"
#include "transducer_config.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TRANSDUCER_MAX_AMPLITUDE_CODE   2047U
#define TRANSDUCER_DEFAULT_AMPLITUDE    500U
#define TRANSDUCER_DURATION_CONTINUOUS     0U

/* Numbered channel IDs: 0..TRANSDUCER_COUNT-1. A-D remain compatibility names. */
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

/* Initialize every configured DAC to code zero and reset every channel OFF.
 * Channel n maps to chip n/4, physical output n%4 (A, B, C, D). */
HAL_StatusTypeDef TransducerArray_Init(I2C_HandleTypeDef *hi2c,
                                       TIM_HandleTypeDef *sample_timer,
                                       GPIO_TypeDef *ldac_port,
                                       uint16_t ldac_pin);

/* Play one channel at the default amplitude. */
HAL_StatusTypeDef TransducerArray_Play(TransducerChannel channel,
                                       uint32_t frequency_hz,
                                       uint32_t duration_ms);

/* Play one channel at a caller-specified amplitude. */
HAL_StatusTypeDef TransducerArray_PlayWithAmplitude(TransducerChannel channel,
                                                    uint32_t frequency_hz,
                                                    uint32_t duration_ms,
                                                    uint16_t amplitude);

/* Play a linear amplitude ramp, then stop. duration_ms must be nonzero.
 * The first/last samples use start_amplitude/end_amplitude respectively.
 * Both amplitudes must be <= TRANSDUCER_MAX_AMPLITUDE_CODE.
 * Replaces any playback already running on this channel. */
HAL_StatusTypeDef TransducerArray_PlayAmplitudeRamp(TransducerChannel channel,
                                                    uint32_t frequency_hz,
                                                    uint32_t duration_ms,
                                                    uint16_t start_amplitude,
                                                    uint16_t end_amplitude);

/* Start channels selected by a nonzero 32-bit mask: bit n selects channel n.
 * configs has TRANSDUCER_COUNT entries; unselected entries/channels are unchanged. */
HAL_StatusTypeDef TransducerArray_PlayTogether(
    const TransducerPlayConfig configs[TRANSDUCER_CHANNEL_COUNT],
    uint32_t channel_mask);

/* Stop one channel; the next sample update removes its output. */
void TransducerArray_Stop(TransducerChannel channel);

/* Stop every channel in the array. */
void TransducerArray_StopAll(void);

/* Return whether the selected channel is currently active. */
bool TransducerArray_IsPlaying(TransducerChannel channel);

/* Generate and send the next sample frame from the sample-timer ISR. */
void TransducerArray_TimerCallback(TIM_HandleTypeDef *htim);

/* Finish a DAC update after the I2C DMA transfer completes. */
void TransducerArray_I2CTxCompleteCallback(I2C_HandleTypeDef *hi2c);

/* Recover the DAC driver state after an I2C transfer error. */
void TransducerArray_I2CErrorCallback(I2C_HandleTypeDef *hi2c);

#ifdef __cplusplus
}
#endif

#endif /* TRANSDUCER_ARRAY_H */
