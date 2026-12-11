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

/**
 * @brief Play A-B-C-D-C-B repeatedly, returning to A, one zone at a time.
 * @param configs Non-NULL array of RESPIRATION_ZONE_COUNT configurations, ordered
 *   A through D. Within each zone's duration_ms the sine amplitude fades in from
 *   0 to amplitude over the first half and back to 0 over the second half.
 *   duration_ms must exceed the soft start + soft stop time and be at most
 *   RESPIRATION_MAX_ZONE_MS.
 * @param cycles Number of complete sequences; zero repeats indefinitely.
 * @return HAL_OK when accepted, HAL_ERROR for invalid settings.
 * @note Nonblocking. Call Respiration_Poll from main. Updating an active loop
 * applies settings at the next zone boundary without resetting A-B-C-D-C-B order.
 */
#define RESPIRATION_ZONE_COUNT   4U
#define RESPIRATION_MAX_ZONE_MS  600000U
HAL_StatusTypeDef respiration_loop(const TransducerPlayConfig configs[RESPIRATION_ZONE_COUNT],
                                   uint32_t cycles);

void Respiration_Poll(void);
void Respiration_Stop(void);

/**
 * @brief Start a moving, overlapping vibration across all configured outputs.
 * @param frequency_hz Carrier frequency in 1..TRANSDUCER_MAX_FREQUENCY_HZ.
 * @param percent Peak intensity, 0..100 of TRANSDUCER_DEFAULT_AMPLITUDE.
 * @param period_ms Breathing cycle duration, 1500..12000 ms.
 * @param inhale_percent Portion of the cycle spent moving upwards, 30..60.
 * @param reverse true if the highest numbered output is physically lowest.
 * @param phase_milli Initial breathing phase, 0..999 (0 = start inhalation).
 * @return HAL_OK if accepted; HAL_ERROR for invalid input or an unavailable array.
 * @note Main context only. At least two outputs are required. Call Guide_Poll
 *   continuously; Guide_Update must renew the 1500 ms lease to keep playing.
 */
HAL_StatusTypeDef Guide_Start(uint32_t frequency_hz, uint32_t percent,
                              uint32_t period_ms, uint32_t inhale_percent,
                              bool reverse, uint32_t phase_milli);

/**
 * @brief Smoothly update the guide and renew its communication lease.
 * @param period_ms Breathing cycle duration, 1500..12000 ms.
 * @param inhale_percent Upwards portion of the cycle, 30..60 percent.
 * @param percent Peak intensity, 0..100 of the default amplitude.
 * @param phase_milli Desired phase, 0..999; 1000 preserves the current phase.
 * @return HAL_OK if accepted; HAL_ERROR if invalid, stopped, or lease expired.
 * @note Phase corrections are limited to 2 percent of one cycle per update.
 */
HAL_StatusTypeDef Guide_Update(uint32_t period_ms, uint32_t inhale_percent,
                               uint32_t percent, uint32_t phase_milli);

/** @brief Stop guidance with the existing soft release. No arguments or return value. */
void Guide_Stop(void);
/** @brief Advance spatial envelopes and enforce the lease in main. No arguments or return value. */
void Guide_Poll(void);
/** @brief Return true only while guidance owns the array and its lease is valid. */
bool Guide_IsActive(void);

/* ------------------------------- hardware interface -------------------------------
   The three callbacks below connect the array to TIM6 and I2C1 and must be called from
   the HAL callbacks (see "Wiring" above); they ignore other timers and buses.
   TimerCallback:  if the previous DAC frame is still being sent, count an underrun and
                   skip this sample; otherwise advance every channel's phase, amplitude
                   ramp and soft-start/stop envelope, compute its DAC code and start the
                   DMA write to the first chip.
   I2CTxComplete:  send the frame to the next chip, or pulse LDAC after the last chip;
                   stop TIM6 once the final zero frame has been sent.
   I2CError:       release every chip's driver state (the outputs keep their last
                   codes); the next timer tick sends a new frame.
   ---------------------------------------------------------------------------------- */

/* Generate and send the next sample frame from the sample-timer ISR. */
void TransducerArray_TimerCallback(TIM_HandleTypeDef *htim);

/* Finish a DAC update after the I2C DMA transfer completes. */
void TransducerArray_I2CTxCompleteCallback(I2C_HandleTypeDef *hi2c);

/* Recover the DAC driver state after an I2C transfer error. */
void TransducerArray_I2CErrorCallback(I2C_HandleTypeDef *hi2c);

/* Start the TIM6 sample interrupt (HAL_TIM_Base_Start_IT) unless it is already running.
 * The Play / Guide / respiration functions call it themselves and the timer stops on its
 * own after the last zero frame, so call it directly only for tests.
 * Returns HAL_OK, HAL_ERROR before TransducerArray_Init(), or the HAL timer status. */
HAL_StatusTypeDef TransducerArray_StartTimer(void);

#ifdef __cplusplus
}
#endif

#endif /* TRANSDUCER_ARRAY_H */
