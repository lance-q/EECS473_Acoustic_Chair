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

typedef enum
{
  TRANSDUCER_PCM_IDLE, TRANSDUCER_PCM_READY, TRANSDUCER_PCM_RUNNING,
  TRANSDUCER_PCM_DRAINING, TRANSDUCER_PCM_STOPPING, TRANSDUCER_PCM_UNDERRUN
} TransducerPcmState;

typedef struct
{
  uint32_t session, next_sequence, free_samples, underruns, transfer_underruns;
  TransducerPcmState state;
} TransducerPcmStatus;

/**
 * @brief Reserve an idle channel for debug PCM, excluding DDS on that channel.
 * @param channel Zero-based output ID, already stopped with its fade finished.
 * @param session Nonzero stream token; stale packets from other tokens are rejected.
 * @param sample_rate Must equal TRANSDUCER_SAMPLE_RATE_HZ; timer settings stay unchanged.
 * @return HAL_OK on reservation; HAL_BUSY for an occupied output/stream; HAL_ERROR
 *   for invalid parameters, initialization, or a compile-time disabled debug mode.
 */
HAL_StatusTypeDef TransducerArray_PcmOpen(TransducerChannel channel, uint32_t session,
                                         uint32_t sample_rate);
/**
 * @brief Atomically publish one validated sample block from main to the timer ISR.
 * @param session Current stream token.
 * @param sequence Expected zero-based packet sequence; duplicates are rejected.
 * @param samples Non-NULL unsigned 12-bit codes, within 2048 +/- default amplitude.
 * @param count Number of samples, 1..TRANSDUCER_PCM_BLOCK_SAMPLES.
 * @return HAL_OK when queued; HAL_ERROR for invalid state, samples, sequence, or space.
 */
HAL_StatusTypeDef TransducerArray_PcmPush(uint32_t session, uint32_t sequence,
                                         const uint16_t *samples, uint32_t count);
/**
 * @brief Start the prebuffered PCM stream with the existing soft envelope.
 * @param session Current stream token; at least one sample must be buffered.
 * @return HAL_OK on start, otherwise HAL_ERROR or the timer-start error.
 */
HAL_StatusTypeDef TransducerArray_PcmStart(uint32_t session);
/**
 * @brief Mark end of input; buffered samples drain before the soft stop.
 * @param session Current running or prebuffering stream token. Marking a short
 *   file before starting avoids a race between its last sample and the END command.
 * @return HAL_OK on acceptance; HAL_ERROR for the wrong token/state.
 */
HAL_StatusTypeDef TransducerArray_PcmEnd(uint32_t session);
/**
 * @brief Discard queued PCM and soft-stop the reserved output (including prefill).
 * @param session Current stream token; stale stop requests are ignored with error.
 * @return HAL_OK on acceptance, including an already stopped matching stream;
 *   HAL_ERROR for a different token or a disabled debug mode.
 */
HAL_StatusTypeDef TransducerArray_PcmStop(uint32_t session);
/**
 * @brief Snapshot PCM credits, state and underrun counters from main context.
 * @param status Non-NULL destination; no PCM sample data is copied.
 * @return None (void).
 */
void TransducerArray_PcmStatus(TransducerPcmStatus *status);

/**
 * @brief Play A, B, C, D sequentially with independent playback settings.
 * @param configs Non-NULL array of four configurations, ordered A through D.
 *   Each duration includes the configured soft start and soft-stop tail and
 *   must exceed their combined duration.
 * @param cycles Number of complete sequences; zero repeats indefinitely.
 * @return HAL_OK on completion; HAL_ERROR for invalid input/uninitialized array;
 *   otherwise the playback timer-start HAL status.
 * @note Blocking: call from main with interrupts enabled. Stops existing outputs
 *   before starting. Waits for each soft-stop tail before starting the next
 *   channel; durations have millisecond polling/delay overhead. Infinite playback
 *   does not return to main to service laptop commands.
 */
HAL_StatusTypeDef respiration_loop(const TransducerPlayConfig configs[4],
                                    uint32_t cycles);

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
