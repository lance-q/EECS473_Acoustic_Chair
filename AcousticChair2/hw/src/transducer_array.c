#include "transducer_array.h"

#include "mcp4728.h"

#define TRANSDUCER_CHANNEL_MASK_ALL (UINT32_MAX >> (32U - TRANSDUCER_COUNT))
#define SINE_TABLE_BITS             6U
#define SINE_TABLE_SIZE             (1U << SINE_TABLE_BITS)
#define PHASE_INDEX_SHIFT           (32U - SINE_TABLE_BITS)
#define DAC_MID_SCALE               2048

typedef struct
{
  uint32_t phase;
  uint32_t phase_increment;
  uint32_t samples_remaining;
  uint16_t amplitude;
  uint16_t ramp_start_amplitude;
  uint16_t ramp_end_amplitude;
  uint32_t ramp_intervals;
  uint32_t ramp_elapsed;
  bool continuous;
  bool active;
} TransducerChannelState;

/* One full sine-wave cycle stored as signed Q15 samples. */
static const int16_t sine_table[SINE_TABLE_SIZE] =
{
       0,   3212,   6393,   9512,  12539,  15446,  18204,  20787,
   23170,  25329,  27245,  28898,  30273,  31356,  32137,  32609,
   32767,  32609,  32137,  31356,  30273,  28898,  27245,  25329,
   23170,  20787,  18204,  15446,  12539,   9512,   6393,   3212,
       0,  -3212,  -6393,  -9512, -12539, -15446, -18204, -20787,
  -23170, -25329, -27245, -28898, -30273, -31356, -32137, -32609,
  -32767, -32609, -32137, -31356, -30273, -28898, -27245, -25329,
  -23170, -20787, -18204, -15446, -12539,  -9512,  -6393,  -3212
};

static MCP4728_HandleTypeDef dacs[TRANSDUCER_DAC_COUNT];
/* A complete frame is kept stable while DMA sends each chip in turn. */
static uint16_t frame[TRANSDUCER_DAC_COUNT * 4U];
static volatile bool frame_busy;
static volatile uint32_t transfer_dac;
static TIM_HandleTypeDef *waveform_timer;
static volatile TransducerChannelState channels[TRANSDUCER_CHANNEL_COUNT];
static bool initialized;
static volatile bool stop_timer_after_transfer;
static volatile uint32_t underrun_count;

/**
 * @brief Check the supported frequency and amplitude limits for one configuration.
 *
 * @param config Configuration to inspect; NULL is rejected.
 * @return true for a non-NULL configuration with valid frequency/amplitude; false otherwise.
 * @note Any duration value is accepted here; ramp callers separately reject duration zero.
 */
static bool TransducerArray_ConfigIsValid(const TransducerPlayConfig *config)
{
  return (config != NULL) &&
         (config->frequency_hz > 0U) &&
         (config->frequency_hz <= TRANSDUCER_MAX_FREQUENCY_HZ) &&
         (config->amplitude <= TRANSDUCER_MAX_AMPLITUDE_CODE);
}

/**
 * @brief Convert milliseconds to whole sample intervals, rounding up.
 *
 * @param duration_ms Duration in milliseconds; zero converts to zero samples.
 * @return Rounded-up sample count, capped at UINT32_MAX.
 * @note Uses the exact timer interval. Callers interpret a zero duration as continuous playback.
 */
static uint32_t TransducerArray_DurationToSamples(uint32_t duration_ms)
{
  uint64_t samples = ((uint64_t)duration_ms * 1000U +
                      TRANSDUCER_SAMPLE_PERIOD_TICKS - 1U) /
                     TRANSDUCER_SAMPLE_PERIOD_TICKS;

  if (samples > UINT32_MAX)
  {
    return UINT32_MAX;
  }

  return (uint32_t)samples;
}

/**
 * @brief Convert sine frequency into a 32-bit phase advance per sample.
 *
 * @param frequency_hz Sine-wave frequency in Hz, from 1 to TRANSDUCER_MAX_FREQUENCY_HZ.
 * @return Phase increment; a full cycle corresponds to 2^32 phase units.
 * @note Caller must validate the frequency before using this helper.
 */
static uint32_t TransducerArray_FrequencyToPhaseIncrement(uint32_t frequency_hz)
{
  return (uint32_t)(((uint64_t)frequency_hz *
                     TRANSDUCER_SAMPLE_PERIOD_TICKS << 32) / 1000000U);
}

/**
 * @brief Calculate a midpoint-centered sine sample from the current phase and amplitude.
 *
 * @param channel Non-NULL pointer to the channel state to read; state is not advanced here.
 * @return DAC code clamped to 0..MCP4728_MAX_CODE.
 */
static uint16_t TransducerArray_GetSample(
    const volatile TransducerChannelState *channel)
{
  uint32_t index = channel->phase >> PHASE_INDEX_SHIFT;
  int32_t scaled = ((int32_t)sine_table[index] * channel->amplitude) / 32767;
  int32_t sample = DAC_MID_SCALE + scaled;

  if (sample < 0){
    sample = 0;
  }
  else if (sample > (int32_t)MCP4728_MAX_CODE){
    sample = MCP4728_MAX_CODE;
  }

  return (uint16_t)sample;
}

/**
 * @brief Replace one channel state with a fresh playback request and zero phase.
 *
 * @param channel Zero-based output ID, from 0 to TRANSDUCER_COUNT - 1.
 * @param config Non-NULL, already validated frequency, duration, and amplitude settings.
 * @return None (void).
 * @note Caller must prevent concurrent ISR state updates and validate the channel/configuration.
 * @note Marks the channel active and clears any previous ramp; does not start the timer.
 */
static void TransducerArray_LoadChannel(TransducerChannel channel,
                                        const TransducerPlayConfig *config)
{
  channels[channel].phase = 0U;
  channels[channel].phase_increment = TransducerArray_FrequencyToPhaseIncrement(config->frequency_hz);
  channels[channel].samples_remaining = TransducerArray_DurationToSamples(config->duration_ms);
  channels[channel].amplitude = config->amplitude;
  channels[channel].ramp_intervals = 0U;
  channels[channel].ramp_elapsed = 0U;
  channels[channel].continuous = (config->duration_ms == TRANSDUCER_DURATION_CONTINUOUS);
  channels[channel].active = true;
}

/**
 * @brief Check whether any configured output still has active playback.
 *
 * @par Arguments
 * None.
 * @return true if at least one channel is active; false if all channels are inactive.
 */
static bool TransducerArray_AnyChannelActive(void)
{
  uint32_t channel;

  for (channel = 0U; channel < TRANSDUCER_CHANNEL_COUNT; channel++)
  {
    if (channels[channel].active) return true;
  }
  return false;
}

/**
 * @brief Start sample interrupts unless the configured timer is already busy.
 *
 * @par Arguments
 * None.
 * @return HAL_OK if already busy; otherwise the status returned by HAL_TIM_Base_Start_IT().
 * @note Requires successful array initialization and a valid waveform_timer pointer.
 */
static HAL_StatusTypeDef TransducerArray_StartTimer(void)
{
  if (waveform_timer->State == HAL_TIM_STATE_BUSY) return HAL_OK;

  return HAL_TIM_Base_Start_IT(waveform_timer);
}

/* TransducerArray_Init():
 * See transducer_array.h for purpose, arguments, and return value. */
HAL_StatusTypeDef TransducerArray_Init(I2C_HandleTypeDef *hi2c,
                                       TIM_HandleTypeDef *sample_timer,
                                       GPIO_TypeDef *ldac_port,
                                       uint16_t ldac_pin)
{
  HAL_StatusTypeDef status;
  uint32_t channel;

  if ((hi2c == NULL) || (sample_timer == NULL) || (ldac_port == NULL))
  {
    return HAL_ERROR;
  }

  for (channel = 0U; channel < TRANSDUCER_CHANNEL_COUNT; channel++)
  {
    channels[channel].phase = 0U;
    channels[channel].phase_increment = 0U;
    channels[channel].samples_remaining = 0U;
    channels[channel].amplitude = 0U;
    channels[channel].ramp_start_amplitude = 0U;
    channels[channel].ramp_end_amplitude = 0U;
    channels[channel].ramp_intervals = 0U;
    channels[channel].ramp_elapsed = 0U;
    channels[channel].continuous = false;
    channels[channel].active = false;
  }

  waveform_timer = sample_timer;
  stop_timer_after_transfer = false;
  underrun_count = 0U;

  initialized = false;
  frame_busy = false;
  for (uint32_t chip = 0U; chip < TRANSDUCER_DAC_COUNT; chip++)
  {
    status = MCP4728_Init(&dacs[chip], hi2c,
                         MCP4728_DEFAULT_ADDRESS + chip, ldac_port, ldac_pin);
    if (status != HAL_OK) return status;
  }
  initialized = true;

  return status;
}

/* TransducerArray_Play():
 * See transducer_array.h for purpose, arguments, and return value. */
HAL_StatusTypeDef TransducerArray_Play(TransducerChannel channel,
                                       uint32_t frequency_hz,
                                       uint32_t duration_ms)
{
  return TransducerArray_PlayWithAmplitude(channel,
                                           frequency_hz,
                                           duration_ms,
                                           TRANSDUCER_DEFAULT_AMPLITUDE);
}

/* TransducerArray_PlayWithAmplitude():
 * See transducer_array.h for purpose, arguments, and return value. */
HAL_StatusTypeDef TransducerArray_PlayWithAmplitude(TransducerChannel channel,
                                                    uint32_t frequency_hz,
                                                    uint32_t duration_ms,
                                                    uint16_t amplitude)
{
  TransducerPlayConfig config =
  {
    .frequency_hz = frequency_hz,
    .duration_ms = duration_ms,
    .amplitude = amplitude
  };
  uint32_t interrupt_state;

  if (!initialized || (channel >= TRANSDUCER_CHANNEL_COUNT) ||
      !TransducerArray_ConfigIsValid(&config))
  {
    return HAL_ERROR;
  }

  interrupt_state = __get_PRIMASK();
  __disable_irq();
  TransducerArray_LoadChannel(channel, &config);
  stop_timer_after_transfer = false;
  if (interrupt_state == 0U)
  {
    __enable_irq();
  }

  return TransducerArray_StartTimer();
}

/* TransducerArray_PlayAmplitudeRamp():
 * See transducer_array.h for purpose, arguments, and return value. */
HAL_StatusTypeDef TransducerArray_PlayAmplitudeRamp(TransducerChannel channel,
                                                    uint32_t frequency_hz,
                                                    uint32_t duration_ms,
                                                    uint16_t start_amplitude,
                                                    uint16_t end_amplitude)
{
  TransducerPlayConfig config =
  {
    .frequency_hz = frequency_hz,
    .duration_ms = duration_ms,
    .amplitude = start_amplitude
  };
  uint32_t interrupt_state;

  if (!initialized || ((uint32_t)channel >= TRANSDUCER_CHANNEL_COUNT) ||
      !TransducerArray_ConfigIsValid(&config) || (duration_ms == 0U) ||
      (end_amplitude > TRANSDUCER_MAX_AMPLITUDE_CODE))
  {
    return HAL_ERROR;
  }

  interrupt_state = __get_PRIMASK();
  __disable_irq();
  TransducerArray_LoadChannel(channel, &config);
  channels[channel].ramp_start_amplitude = start_amplitude;
  channels[channel].ramp_end_amplitude = end_amplitude;
  channels[channel].ramp_intervals = channels[channel].samples_remaining - 1U;
  stop_timer_after_transfer = false;
  if (interrupt_state == 0U)
  {
    __enable_irq();
  }

  return TransducerArray_StartTimer();
}

/**
 * @brief Validate and apply a multi-channel start request in one interrupt-protected update.
 *
 * @param configs Non-NULL array of TRANSDUCER_COUNT configurations; only selected entries
 *   are read.
 * @param channel_mask Nonzero 32-bit selection: bit n selects channel n; bits beyond the
 *   configured count must be zero.
 * @param stop_unselected true to stop unselected channels; false to preserve their playback.
 * @return HAL_OK if playback is configured and the timer is running; HAL_ERROR for invalid
 *   arguments or an uninitialized array; otherwise the HAL timer-start status.
 * @note Invalid input is rejected before any state changes; selected channels restart at zero
 *   phase.
 */
static HAL_StatusTypeDef TransducerArray_StartSelected(
    const TransducerPlayConfig configs[TRANSDUCER_CHANNEL_COUNT],
    uint32_t channel_mask, bool stop_unselected)
{
  uint32_t channel;
  uint32_t interrupt_state;

  if (!initialized || (configs == NULL) ||
      ((channel_mask & TRANSDUCER_CHANNEL_MASK_ALL) == 0U) ||
      ((channel_mask & ~TRANSDUCER_CHANNEL_MASK_ALL) != 0U))
  {
    return HAL_ERROR;
  }

  for (channel = 0U; channel < TRANSDUCER_CHANNEL_COUNT; channel++)
  {
    if (((channel_mask & (1U << channel)) != 0U) &&
        !TransducerArray_ConfigIsValid(&configs[channel]))
    {
      return HAL_ERROR;
    }
  }

  interrupt_state = __get_PRIMASK();
  __disable_irq();
  for (channel = 0U; channel < TRANSDUCER_CHANNEL_COUNT; channel++)
  {
    if ((channel_mask & (1U << channel)) != 0U)
    {
      TransducerArray_LoadChannel((TransducerChannel)channel,
                                  &configs[channel]);
    }
    else if (stop_unselected)
    {
      channels[channel].active = false;
      channels[channel].samples_remaining = 0U;
      channels[channel].continuous = false;
    }
  }
  stop_timer_after_transfer = false;
  if (interrupt_state == 0U)
  {
    __enable_irq();
  }

  return TransducerArray_StartTimer();
}

/* TransducerArray_PlayTogether():
 * See transducer_array.h for purpose, arguments, and return value. */
HAL_StatusTypeDef TransducerArray_PlayTogether(
    const TransducerPlayConfig configs[TRANSDUCER_CHANNEL_COUNT],
    uint32_t channel_mask)
{
  return TransducerArray_StartSelected(configs, channel_mask, false);
}

/* TransducerArray_PlayOnly():
 * See transducer_array.h for purpose, arguments, and return value. */
HAL_StatusTypeDef TransducerArray_PlayOnly(
    const TransducerPlayConfig configs[TRANSDUCER_CHANNEL_COUNT],
    uint32_t channel_mask)
{
  return TransducerArray_StartSelected(configs, channel_mask, true);
}

/* TransducerArray_Stop():
 * See transducer_array.h for purpose, arguments, and return value. */
void TransducerArray_Stop(TransducerChannel channel)
{
  uint32_t interrupt_state;

  if (!initialized || (channel >= TRANSDUCER_CHANNEL_COUNT))
  {
    return;
  }

  interrupt_state = __get_PRIMASK();
  __disable_irq();
  channels[channel].active = false;
  channels[channel].samples_remaining = 0U;
  channels[channel].continuous = false;
  if (interrupt_state == 0U)
  {
    __enable_irq();
  }
}

/* TransducerArray_StopAll():
 * See transducer_array.h for purpose, arguments, and return value. */
void TransducerArray_StopAll(void)
{
  uint32_t channel;
  uint32_t interrupt_state;

  if (!initialized)
  {
    return;
  }

  interrupt_state = __get_PRIMASK();
  __disable_irq();
  for (channel = 0U; channel < TRANSDUCER_CHANNEL_COUNT; channel++)
  {
    channels[channel].active = false;
    channels[channel].samples_remaining = 0U;
    channels[channel].continuous = false;
  }
  if (interrupt_state == 0U)
  {
    __enable_irq();
  }
}

/* TransducerArray_IsPlaying():
 * See transducer_array.h for purpose, arguments, and return value. */
bool TransducerArray_IsPlaying(TransducerChannel channel)
{
  if (!initialized || (channel >= TRANSDUCER_CHANNEL_COUNT))
  {
    return false;
  }

  return channels[channel].active;
}

/* TransducerArray_TimerCallback():
 * See transducer_array.h for purpose, arguments, and return value. */
void TransducerArray_TimerCallback(TIM_HandleTypeDef *htim)
{
  bool any_active = false;
  uint32_t channel;
  HAL_StatusTypeDef status;

  if (!initialized || (htim != waveform_timer))
  {
    return;
  }

  if (frame_busy)
  {
    underrun_count++;
    return;
  }

  for (channel = 0U; channel < TRANSDUCER_DAC_COUNT * 4U; channel++)
  {
    frame[channel] = 0U;
  }

  for (channel = 0U; channel < TRANSDUCER_CHANNEL_COUNT; channel++)
  {
    if (channels[channel].active)
    {
      if (channels[channel].ramp_intervals != 0U)
      {
        int32_t delta = (int32_t)channels[channel].ramp_end_amplitude -
                        (int32_t)channels[channel].ramp_start_amplitude;
        channels[channel].amplitude = (uint16_t)(
            (int32_t)channels[channel].ramp_start_amplitude +
            ((int64_t)delta * channels[channel].ramp_elapsed) /
                channels[channel].ramp_intervals);
        channels[channel].ramp_elapsed++;
      }
      frame[channel] = TransducerArray_GetSample(&channels[channel]);
      channels[channel].phase += channels[channel].phase_increment;
      /* Send the final sample before the following callback sends zero. */
      any_active = true;

      if (!channels[channel].continuous)
      {
        if (channels[channel].samples_remaining > 0U)
        {
          channels[channel].samples_remaining--;
        }

        if (channels[channel].samples_remaining == 0U)
        {
          channels[channel].active = false;
        }
      }
    }
  }

  /* Inactive channels (including unused pins on the last DAC) stay zero.
   * Write every chip before pulsing their shared LDAC line. */
  transfer_dac = 0U;
  frame_busy = true;
  stop_timer_after_transfer = !any_active;
  status = MCP4728_WriteFrame_DMA(&dacs[0], &frame[0]);
  if (status != HAL_OK)
  {
    frame_busy = false;
    underrun_count++;
  }
}

/* TransducerArray_I2CTxCompleteCallback():
 * See transducer_array.h for purpose, arguments, and return value. */
void TransducerArray_I2CTxCompleteCallback(I2C_HandleTypeDef *hi2c)
{
  if (!initialized || !frame_busy || (hi2c != dacs[0].hi2c)) return;

  /* The bus is free now. Defer LDAC until all chips have received the frame. */
  MCP4728_CompleteTransfer(&dacs[transfer_dac], hi2c,
                           transfer_dac + 1U == TRANSDUCER_DAC_COUNT);
  transfer_dac++;
  if (transfer_dac < TRANSDUCER_DAC_COUNT)
  {
    if (MCP4728_WriteFrame_DMA(&dacs[transfer_dac],
                              &frame[transfer_dac * 4U]) != HAL_OK)
    {
      frame_busy = false;
      underrun_count++;
    }
    return;
  }

  frame_busy = false;
  if (stop_timer_after_transfer && !TransducerArray_AnyChannelActive())
  {
    HAL_TIM_Base_Stop_IT(waveform_timer);
    stop_timer_after_transfer = false;
  }
}

/* TransducerArray_I2CErrorCallback():
 * See transducer_array.h for purpose, arguments, and return value. */
void TransducerArray_I2CErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (!initialized || (hi2c != dacs[0].hi2c)) return;
  for (uint32_t chip = 0U; chip < TRANSDUCER_DAC_COUNT; chip++)
  {
    MCP4728_ErrorCallback(&dacs[chip], hi2c);
  }
  frame_busy = false; /* The next timer tick retries a complete frame. */
}
