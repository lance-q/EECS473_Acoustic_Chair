#include "transducer_array.h"

#include "mcp4728.h"

#define TRANSDUCER_CHANNEL_MASK_ALL 0x0FU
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

static MCP4728_HandleTypeDef dac;
static TIM_HandleTypeDef *waveform_timer;
static volatile TransducerChannelState channels[TRANSDUCER_CHANNEL_COUNT];
static bool initialized;
static volatile bool stop_timer_after_transfer;
static volatile uint32_t underrun_count;

/* Check that frequency and amplitude are within the supported range. */
static bool TransducerArray_ConfigIsValid(const TransducerPlayConfig *config)
{
  return (config != NULL) &&
         (config->frequency_hz > 0U) &&
         (config->frequency_hz <= TRANSDUCER_MAX_FREQUENCY_HZ) &&
         (config->amplitude <= TRANSDUCER_MAX_AMPLITUDE_CODE);
}

/* Convert a duration in milliseconds to a rounded-up sample count. */
static uint32_t TransducerArray_DurationToSamples(uint32_t duration_ms)
{
  uint64_t samples = ((uint64_t)duration_ms * TRANSDUCER_SAMPLE_RATE_HZ + 999U) / 1000U;

  if (samples > UINT32_MAX)
  {
    return UINT32_MAX;
  }

  return (uint32_t)samples;
}

/* Convert frequency to the per-sample increment for the 32-bit DDS phase. */
static uint32_t TransducerArray_FrequencyToPhaseIncrement(uint32_t frequency_hz)
{
  return (uint32_t)(((uint64_t)frequency_hz << 32) / TRANSDUCER_SAMPLE_RATE_HZ);
}

/* Calculate the current channel sample and clamp it to the DAC range. */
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

/* Reset and configure one channel from a new playback request. */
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

/* Return true if at least one transducer channel is still active. */
static bool TransducerArray_AnyChannelActive(void)
{
  uint32_t channel;

  for (channel = 0U; channel < TRANSDUCER_CHANNEL_COUNT; channel++)
  {
    if (channels[channel].active) return true;
  }
  return false;
}

/* Start periodic sample interrupts unless the timer is already running. */
static HAL_StatusTypeDef TransducerArray_StartTimer(void)
{
  if (waveform_timer->State == HAL_TIM_STATE_BUSY) return HAL_OK;


  return HAL_TIM_Base_Start_IT(waveform_timer);
}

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

  status = MCP4728_Init(&dac,
                        hi2c,
                        MCP4728_DEFAULT_ADDRESS,
                        ldac_port,
                        ldac_pin);
  initialized = (status == HAL_OK);

  return status;
}

HAL_StatusTypeDef TransducerArray_Play(TransducerChannel channel,
                                       uint32_t frequency_hz,
                                       uint32_t duration_ms)
{
  return TransducerArray_PlayWithAmplitude(channel,
                                           frequency_hz,
                                           duration_ms,
                                           TRANSDUCER_DEFAULT_AMPLITUDE);
}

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

HAL_StatusTypeDef TransducerArray_PlayTogether(
    const TransducerPlayConfig configs[TRANSDUCER_CHANNEL_COUNT],
    uint8_t channel_mask)
{
  uint32_t channel;
  uint32_t interrupt_state;

  if (!initialized || (configs == NULL) ||
      ((channel_mask & TRANSDUCER_CHANNEL_MASK_ALL) == 0U) ||
      ((channel_mask & (uint8_t)~TRANSDUCER_CHANNEL_MASK_ALL) != 0U))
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
  }
  stop_timer_after_transfer = false;
  if (interrupt_state == 0U)
  {
    __enable_irq();
  }

  return TransducerArray_StartTimer();
}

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

bool TransducerArray_IsPlaying(TransducerChannel channel)
{
  if (!initialized || (channel >= TRANSDUCER_CHANNEL_COUNT))
  {
    return false;
  }

  return channels[channel].active;
}

void TransducerArray_TimerCallback(TIM_HandleTypeDef *htim)
{
  uint16_t samples[TRANSDUCER_CHANNEL_COUNT] = {0U, 0U, 0U, 0U};
  bool any_active = false;
  uint32_t channel;
  HAL_StatusTypeDef status;

  if (!initialized || (htim != waveform_timer))
  {
    return;
  }

  if (MCP4728_IsBusy(&dac))
  {
    underrun_count++;
    return;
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
      samples[channel] = TransducerArray_GetSample(&channels[channel]);
      channels[channel].phase += channels[channel].phase_increment;
      /* Send the final sample before the following callback sends zero. */
      any_active = true;

      if (channels[channel].continuous)
      {
        any_active = true;
      }
      else
      {
        if (channels[channel].samples_remaining > 0U)
        {
          channels[channel].samples_remaining--;
        }

        if (channels[channel].samples_remaining == 0U)
        {
          channels[channel].active = false;
        }
        else
        {
          any_active = true;
        }
      }
    }
  }

  /* End with one synchronized zero frame instead of leaving a DC output. */
  if (!any_active)
  {
    samples[0] = 0U;
    samples[1] = 0U;
    samples[2] = 0U;
    samples[3] = 0U;
  }

  status = MCP4728_WriteABC_DMA(&dac, samples[0], samples[1], samples[2], samples[3]);
  if (status == HAL_OK)
  {
    stop_timer_after_transfer = !any_active;
  }
  else
  {
    underrun_count++;
  }
}

void TransducerArray_I2CTxCompleteCallback(I2C_HandleTypeDef *hi2c)
{
  MCP4728_TxCompleteCallback(&dac, hi2c);

  if (initialized && (hi2c == dac.hi2c) && stop_timer_after_transfer &&
      !TransducerArray_AnyChannelActive())
  {
    HAL_TIM_Base_Stop_IT(waveform_timer);
    stop_timer_after_transfer = false;
  }
}

void TransducerArray_I2CErrorCallback(I2C_HandleTypeDef *hi2c)
{
  MCP4728_ErrorCallback(&dac, hi2c);
}
