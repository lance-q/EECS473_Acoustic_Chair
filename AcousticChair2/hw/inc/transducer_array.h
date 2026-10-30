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

/* Channels are zero-based: 0..TRANSDUCER_COUNT-1. */
typedef uint32_t TransducerChannel;
#define TRANSDUCER_CHANNEL_COUNT TRANSDUCER_COUNT
/* Compatibility names for existing callers; numbered IDs also work above D. */
#define TRANSDUCER_CHANNEL_A 0U
#define TRANSDUCER_CHANNEL_B 1U
#define TRANSDUCER_CHANNEL_C 2U
#define TRANSDUCER_CHANNEL_D 3U

typedef struct
{
  uint32_t frequency_hz; /**< Sine frequency in Hz: 1..TRANSDUCER_MAX_FREQUENCY_HZ. */
  uint32_t duration_ms;  /**< Duration in milliseconds; 0 means continuous playback. */
  uint16_t amplitude;   /**< Peak amplitude in DAC codes: 0..TRANSDUCER_MAX_AMPLITUDE_CODE. */
} TransducerPlayConfig;

/**
 * @brief Initialize the configured DACs and channel states with every output OFF.
 *
 * @param hi2c Non-NULL handle for the initialized I2C bus shared by all DACs.
 * @param sample_timer Non-NULL initialized timer configured for TRANSDUCER_SAMPLE_PERIOD_TICKS.
 * @param ldac_port Non-NULL GPIO port for the shared DAC LDAC output.
 * @param ldac_pin HAL GPIO pin mask for the shared LDAC output (for example, GPIO_PIN_1).
 * @return HAL_OK if every DAC was initialized; HAL_ERROR for NULL handles; otherwise the first
 *   failing DAC/HAL status.
 * @note Call once from main after peripheral initialization, before playback or laptop commands.
 * @note The supplied peripheral handles must remain valid throughout playback; the timer is not
 *   started here.
 */
HAL_StatusTypeDef TransducerArray_Init(I2C_HandleTypeDef *hi2c,
                                       TIM_HandleTypeDef *sample_timer,
                                       GPIO_TypeDef *ldac_port,
                                       uint16_t ldac_pin);

/**
 * @brief Start or replace one sine wave at TRANSDUCER_DEFAULT_AMPLITUDE.
 *
 * @param channel Zero-based output ID, from 0 to TRANSDUCER_COUNT - 1.
 * @param frequency_hz Sine-wave frequency in Hz, from 1 to TRANSDUCER_MAX_FREQUENCY_HZ.
 * @param duration_ms Playback time in milliseconds; 0 means continuous playback until stopped.
 * @return HAL_OK if playback is configured and the timer is running; HAL_ERROR for invalid
 *   arguments or an uninitialized array; otherwise the HAL timer-start status.
 * @note Call from main context after TransducerArray_Init(); replaces selected playback and
 *   resets its phase.
 */
HAL_StatusTypeDef TransducerArray_Play(TransducerChannel channel,
                                       uint32_t frequency_hz,
                                       uint32_t duration_ms);

/**
 * @brief Start or replace one sine wave with a chosen amplitude.
 *
 * @param channel Zero-based output ID, from 0 to TRANSDUCER_COUNT - 1.
 * @param frequency_hz Sine-wave frequency in Hz, from 1 to TRANSDUCER_MAX_FREQUENCY_HZ.
 * @param duration_ms Playback time in milliseconds; 0 means continuous playback until stopped.
 * @param amplitude Peak sine amplitude in DAC codes, from 0 to TRANSDUCER_MAX_AMPLITUDE_CODE.
 * @return HAL_OK if playback is configured and the timer is running; HAL_ERROR for invalid
 *   arguments or an uninitialized array; otherwise the HAL timer-start status.
 * @note Call from main context after TransducerArray_Init(); replaces selected playback and
 *   resets its phase.
 * @note Amplitude 0 holds DAC midpoint during playback; use TransducerArray_Stop()
 *   for an OFF output (code zero).
 */
HAL_StatusTypeDef TransducerArray_PlayWithAmplitude(TransducerChannel channel,
                                                    uint32_t frequency_hz,
                                                    uint32_t duration_ms,
                                                    uint16_t amplitude);

/**
 * @brief Play a sine wave with a linear amplitude ramp, then stop it.
 *
 * @param channel Zero-based output ID, from 0 to TRANSDUCER_COUNT - 1.
 * @param frequency_hz Sine-wave frequency in Hz, from 1 to TRANSDUCER_MAX_FREQUENCY_HZ.
 * @param duration_ms Ramp time in milliseconds; must be greater than zero.
 * @param start_amplitude First-sample peak amplitude in DAC codes, from 0 to
 *   TRANSDUCER_MAX_AMPLITUDE_CODE.
 * @param end_amplitude Last-sample peak amplitude in the same range as start_amplitude.
 * @return HAL_OK if playback is configured and the timer is running; HAL_ERROR for invalid
 *   arguments or an uninitialized array; otherwise the HAL timer-start status.
 * @note Call from main context after TransducerArray_Init(); replaces selected playback and
 *   resets its phase.
 * @note Duration is rounded up to complete samples. A one-sample ramp uses only start_amplitude.
 * @note A final zero frame follows the ramp; amplitude zero during the ramp still means DAC
 *   midpoint.
 */
HAL_StatusTypeDef TransducerArray_PlayAmplitudeRamp(TransducerChannel channel,
                                                    uint32_t frequency_hz,
                                                    uint32_t duration_ms,
                                                    uint16_t start_amplitude,
                                                    uint16_t end_amplitude);

/**
 * @brief Start selected channels together while preserving all unselected channels.
 *
 * @param configs Non-NULL array of TRANSDUCER_COUNT configurations; only selected entries
 *   are read.
 * @param channel_mask Nonzero 32-bit selection: bit n selects channel n; bits beyond the
 *   configured count must be zero.
 * @return HAL_OK if playback is configured and the timer is running; HAL_ERROR for invalid
 *   arguments or an uninitialized array; otherwise the HAL timer-start status.
 * @note Call from main context after TransducerArray_Init(); replaces selected playback and
 *   resets its phase.
 * @note All selected configurations are validated before any playback state changes.
 */
HAL_StatusTypeDef TransducerArray_PlayTogether(
    const TransducerPlayConfig configs[TRANSDUCER_CHANNEL_COUNT],
    uint32_t channel_mask);

/**
 * @brief Start selected channels together and stop every unselected channel atomically.
 *
 * @param configs Non-NULL array of TRANSDUCER_COUNT configurations; only selected entries
 *   are read.
 * @param channel_mask Nonzero 32-bit selection: bit n selects channel n; bits beyond the
 *   configured count must be zero.
 * @return HAL_OK if playback is configured and the timer is running; HAL_ERROR for invalid
 *   arguments or an uninitialized array; otherwise the HAL timer-start status.
 * @note Call from main context after TransducerArray_Init(); replaces selected playback and
 *   resets its phase.
 * @note Used by START_ALL. Invalid arguments leave every channel unchanged.
 */
HAL_StatusTypeDef TransducerArray_PlayOnly(
    const TransducerPlayConfig configs[TRANSDUCER_CHANNEL_COUNT],
    uint32_t channel_mask);

/**
 * @brief Mark one channel OFF and schedule zero output at the next sample update.
 *
 * @param channel Zero-based output ID, from 0 to TRANSDUCER_COUNT - 1.
 * @return None (void).
 * @note Invalid IDs and calls before initialization are ignored.
 * @note An in-flight frame may finish first; this function does not wait for physical output to
 *   reach zero.
 */
void TransducerArray_Stop(TransducerChannel channel);

/**
 * @brief Mark every configured channel OFF; the next completed zero frame ends sampling.
 *
 * @par Arguments
 * None.
 * @return None (void).
 * @note Calls before initialization are ignored. An in-flight frame may finish before the zero
 *   frame.
 */
void TransducerArray_StopAll(void);

/**
 * @brief Check whether a channel still has active playback scheduled.
 *
 * @param channel Zero-based output ID, from 0 to TRANSDUCER_COUNT - 1.
 * @return true if playback is active; false if stopped, finished, invalid, or not initialized.
 * @note This reports software state, not measured voltage or completion of the final zero frame.
 */
bool TransducerArray_IsPlaying(TransducerChannel channel);

/**
 * @brief Generate the next sample frame and begin sending it to the DAC array.
 *
 * @param htim Timer handle supplied by HAL_TIM_PeriodElapsedCallback(); other timers are
 *   ignored.
 * @return None (void).
 * @note Forward the sample-timer HAL callback here. Runs in interrupt context.
 * @note If the previous frame is still transmitting, skip this tick and count an underrun.
 */
void TransducerArray_TimerCallback(TIM_HandleTypeDef *htim);

/**
 * @brief Continue a DAC frame transfer or latch it after its final chip completes.
 *
 * @param hi2c I2C handle supplied by HAL_I2C_MasterTxCpltCallback(); unrelated buses are
 *   ignored.
 * @return None (void).
 * @note Forward the HAL transmit-completion callback here; do not call it before DMA has completed.
 * @note Pulse shared LDAC only after the final chip; stop the timer after the final zero frame.
 */
void TransducerArray_I2CTxCompleteCallback(I2C_HandleTypeDef *hi2c);

/**
 * @brief Release array transfer state after an I2C error so a later tick can send again.
 *
 * @param hi2c I2C handle supplied by HAL_I2C_ErrorCallback(); unrelated buses are ignored.
 * @return None (void).
 * @note Forward the HAL error callback here. Recovery clears busy flags; it does not guarantee
 *   bus repair.
 */
void TransducerArray_I2CErrorCallback(I2C_HandleTypeDef *hi2c);

#ifdef __cplusplus
}
#endif

#endif /* TRANSDUCER_ARRAY_H */
