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

/* Play one channel at the default amplitude, using the configured soft start.
 * Duration includes attack; a soft-stop tail follows finite playback. */
HAL_StatusTypeDef TransducerArray_Play(TransducerChannel channel,
                                       uint32_t frequency_hz,
                                       uint32_t duration_ms);

/* Play with a caller-specified amplitude. Smooth gain/bias on startup; preserve
 * phase and smooth amplitude when updating an output that is already running. */
HAL_StatusTypeDef TransducerArray_PlayWithAmplitude(TransducerChannel channel,
                                                    uint32_t frequency_hz,
                                                    uint32_t duration_ms,
                                                    uint16_t amplitude);

/* Play a linear amplitude ramp, then stop. duration_ms must be nonzero.
 * The underlying sine amplitude ramps from start_amplitude to end_amplitude.
 * The soft envelope also fades the DAC bias and adds a release after duration_ms.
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

/**
 * @brief Start only selected channels and stop unselected channels in one update.
 * @param configs Non-NULL array of TRANSDUCER_COUNT playback configurations.
 * @param channel_mask Nonzero 32-bit mask; bit n selects zero-based channel n.
 * @return HAL_OK if started; HAL_ERROR for invalid input/uninitialized array;
 *   otherwise the timer-start HAL status. Invalid input changes no channels.
 * @note Call from main. Used by the laptop's START_ALL command; the existing
 *   waveform generation and the DAC transfer path are shared with other APIs.
 *   Unselected outputs finish a soft-stop tail after their playback flag clears.
 */
HAL_StatusTypeDef TransducerArray_PlayOnly(
    const TransducerPlayConfig configs[TRANSDUCER_CHANNEL_COUNT],
    uint32_t channel_mask);

/* Request a soft stop. Returns immediately; the waveform and DC bias fade to
 * zero over TRANSDUCER_SOFT_STOP_MS before sampling stops. Repeated stops do not
 * restart the fade. Invalid channels and calls before initialization are ignored. */
void TransducerArray_Stop(TransducerChannel channel);

/* Request a soft stop on every channel, including group playback. */
void TransducerArray_StopAll(void);

/* Report requested playback state. Returns false immediately on stop or duration
 * expiry even while the soft-stop tail is still being rendered. */
bool TransducerArray_IsPlaying(TransducerChannel channel);

/**
 * @brief Change the sine amplitude of an output that is already playing.
 * @param channel Zero-based output ID.
 * @param amplitude New peak code, 0..TRANSDUCER_MAX_AMPLITUDE_CODE.
 * @param ramp_ms Smoothstep transition length; 0 applies the value immediately.
 * @return HAL_OK on success; HAL_ERROR if invalid or the output is not playing.
 * @note Phase, frequency, duration and the DC-bias envelope are unchanged.
 */
HAL_StatusTypeDef TransducerArray_SetAmplitude(TransducerChannel channel,
                                               uint16_t amplitude,
                                               uint32_t ramp_ms);

/**
 * @brief Test helper: loop a continuous sine wave on channel A only.
 * @param frequency_hz Sine frequency, 1..TRANSDUCER_MAX_FREQUENCY_HZ.
 * @param amplitude Peak code, 0..TRANSDUCER_MAX_AMPLITUDE_CODE.
 * @return HAL_OK if started; HAL_ERROR for invalid input or before Init.
 * @note Plays until TransducerArray_Stop(TRANSDUCER_CHANNEL_A) or StopAll.
 *   Other channels are not touched.
 */
HAL_StatusTypeDef TransducerArray_TestChannelA(uint32_t frequency_hz,
                                               uint16_t amplitude);

/* Respiration sweep: an intensity "spot" glides A -> D while inhaling, D -> A
 * while exhaling, then rests on A during the pause. Each output's amplitude is a
 * raised-cosine window of its distance from the spot, so neighbours overlap. */
#define RESPIRATION_ZONE_COUNT       4U
#define RESPIRATION_UPDATE_MS        20U    /* control rate: 50 Hz */
#define RESPIRATION_FADE_IN_MS       1000U  /* whole-loop fade-in on start */
#define RESPIRATION_MIN_PHASE_MS     200U
#define RESPIRATION_MAX_PHASE_MS     60000U
#define RESPIRATION_MIN_WIDTH_X100   50U
#define RESPIRATION_MAX_WIDTH_X100   400U

typedef struct
{
  uint32_t inhale_ms;   /* A -> D glide, MIN..MAX_PHASE_MS */
  uint32_t exhale_ms;   /* D -> A glide, MIN..MAX_PHASE_MS */
  uint32_t pause_ms;    /* rest on A, 0..MAX_PHASE_MS */
  uint32_t width_x100;  /* window reach in zones x100; silent beyond it */
  uint32_t frequency_hz[RESPIRATION_ZONE_COUNT];        /* ordered A..D */
  uint16_t amplitude[RESPIRATION_ZONE_COUNT];           /* peak code at spot */
} RespirationConfig;

/**
 * @brief Start, or update, the smooth A-D-A respiration sweep.
 * @param config Non-NULL validated sweep settings.
 * @param cycles Number of complete breaths; zero repeats indefinitely.
 * @return HAL_OK when accepted, HAL_ERROR for invalid settings.
 * @note Nonblocking; call Respiration_Poll from main. All RESPIRATION_ZONE_COUNT
 * outputs stay on (DC bias) for the whole loop and only their sine amplitude
 * changes. Updating an active loop keeps the current point in the breath.
 */
HAL_StatusTypeDef respiration_loop(const RespirationConfig *config, uint32_t cycles);

void Respiration_Poll(void);
void Respiration_Stop(void);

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
