#include "transducer_array.h"

#include "mcp4728.h"

#define TRANSDUCER_CHANNEL_MASK_ALL (UINT32_MAX >> (32U - TRANSDUCER_COUNT))
#define SINE_TABLE_BITS             6U
#define SINE_TABLE_SIZE             (1U << SINE_TABLE_BITS)
#define PHASE_INDEX_SHIFT           (32U - SINE_TABLE_BITS)
#define DAC_MID_SCALE               2048
#define SOFT_GAIN_FULL              32768U
#define SOFT_START_SAMPLES \
  ((TRANSDUCER_SAMPLE_RATE_HZ * TRANSDUCER_SOFT_START_MS + 999U) / 1000U)
#define SOFT_STOP_SAMPLES \
  ((TRANSDUCER_SAMPLE_RATE_HZ * TRANSDUCER_SOFT_STOP_MS + 999U) / 1000U)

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
  /* Gain scales the entire DAC signal, including its 2048-code DC bias. */
  uint16_t gain;
  uint16_t gain_start;
  uint16_t gain_target;
  uint16_t current_amplitude;
  uint16_t amplitude_start;
  uint32_t gain_intervals;
  uint32_t gain_elapsed;
  uint32_t amplitude_intervals;
  uint32_t amplitude_elapsed;
  bool continuous;
  bool active; /* Requested playback; a release may still be generating samples. */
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
#if TRANSDUCER_DAC_COUNT > 1U
/* Only multi-chip builds need a frame that outlives the timer callback. */
static uint16_t pending_frame[TRANSDUCER_DAC_COUNT * 4U];
static volatile bool frame_busy;
static volatile uint32_t transfer_dac;
#endif
static TIM_HandleTypeDef *waveform_timer;
static volatile TransducerChannelState channels[TRANSDUCER_CHANNEL_COUNT];
static bool initialized;
static volatile bool stop_timer_after_transfer;
static volatile uint32_t underrun_count;

/* Main is the single producer; the timer ISR is the single consumer. Publish
 * head only after copying a complete packet, so an ISR never sees partial data. */
static struct
{
  uint16_t samples[TRANSDUCER_DEBUG_PCM ? TRANSDUCER_PCM_CAPACITY : 1U];
  volatile uint32_t head, tail, session, next_sequence, underruns;
  volatile TransducerPcmState state;
  TransducerChannel channel;
  uint16_t last_sample;
  bool end_received;
} pcm;

/* An occupied PCM channel cannot be overwritten by a normal DDS request. */
static bool TransducerArray_PcmOwns(TransducerChannel channel)
{
  return (pcm.state != TRANSDUCER_PCM_IDLE) && (pcm.channel == channel);
}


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
  int32_t scaled = ((int32_t)sine_table[index] * channel->current_amplitude) / 32767;
  int32_t sample = DAC_MID_SCALE + scaled;

  if (sample < 0){
    sample = 0;
  }
  else if (sample > (int32_t)MCP4728_MAX_CODE){
    sample = MCP4728_MAX_CODE;
  }

  return (uint16_t)(((uint32_t)sample * channel->gain) / SOFT_GAIN_FULL);
}

/**
 * @brief Interpolate with a smoothstep curve, whose slope is zero at both ends.
 * @param start Initial gain or amplitude, from 0 to SOFT_GAIN_FULL.
 * @param target Final value in the same range.
 * @param elapsed Number of elapsed sample intervals, from zero upwards.
 * @param intervals Transition length; zero selects target immediately.
 * @return Interpolated value, or target once the transition has finished.
 * @note Uses 32-bit progress division and a 64-bit multiply/shift for the curve.
 */
static uint16_t TransducerArray_SmoothValue(uint16_t start, uint16_t target,
                                           uint32_t elapsed, uint32_t intervals)
{
  if ((intervals == 0U) || (elapsed >= intervals)) return target;
  uint32_t position = (elapsed * SOFT_GAIN_FULL) / intervals;
  /* Evaluate the polynomial before rounding so the envelope stays monotonic. */
  uint64_t curve = (uint64_t)position * position *
                   (3U * SOFT_GAIN_FULL - 2U * position);
  uint32_t weight = (uint32_t)(curve / ((uint64_t)SOFT_GAIN_FULL * SOFT_GAIN_FULL));
  int32_t delta = (int32_t)target - (int32_t)start;
  return (uint16_t)((int32_t)start + (delta * (int32_t)weight) / (int32_t)SOFT_GAIN_FULL);
}

/**
 * @brief Retarget the output envelope from its current level without a jump.
 * @param channel Non-NULL state to change; caller protects against ISR updates.
 * @param target Envelope gain: 0 is OFF, SOFT_GAIN_FULL is normal playback.
 * @param intervals Number of sample intervals for the transition; zero disables it.
 * @return None (void).
 */
static void TransducerArray_SetGain(volatile TransducerChannelState *channel,
                                    uint16_t target, uint32_t intervals)
{
  channel->gain_start = channel->gain;
  channel->gain_target = target;
  channel->gain_elapsed = 0U;
  channel->gain_intervals = channel->gain == target ? 0U : intervals;
  if (channel->gain_intervals == 0U) channel->gain = target;
}

/**
 * @brief Schedule a soft stop while retaining the last amplitude and phase.
 * @param channel Non-NULL state; caller protects against concurrent ISR updates.
 * @return None (void). An already stopping/stopped channel is unchanged.
 * @note Clear logical playback immediately; continue output until gain reaches zero.
 */
static void TransducerArray_ReleaseChannel(volatile TransducerChannelState *channel)
{
  if ((pcm.state != TRANSDUCER_PCM_IDLE) && (channel == &channels[pcm.channel]))
  {
    pcm.head = pcm.tail; /* Discard queued audio on any explicit stop. */
    /* A stop before the first attack tick has no tail to render. Otherwise
     * the inactive zero-gain channel would never enter the PCM ISR branch. */
    if (channel->gain == 0U) pcm.state = TRANSDUCER_PCM_IDLE;
    else if (pcm.state != TRANSDUCER_PCM_UNDERRUN) pcm.state = TRANSDUCER_PCM_STOPPING;
  }
  if (!channel->active) return;
  channel->active = false;
  channel->samples_remaining = 0U;
  channel->continuous = false;
  channel->ramp_intervals = 0U;
  channel->amplitude = channel->current_amplitude;
  channel->amplitude_intervals = 0U;
  TransducerArray_SetGain(channel, 0U, SOFT_STOP_SAMPLES);
}

/**
 * @brief Advance output-gain and amplitude smoothing by one sample interval.
 * @param channel Non-NULL state belonging to an active or releasing output.
 * @return None (void). Updates rendered amplitude/gain; does not advance phase.
 */
static void TransducerArray_AdvanceEnvelope(volatile TransducerChannelState *channel)
{
  channel->gain = TransducerArray_SmoothValue(
      channel->gain_start, channel->gain_target,
      channel->gain_elapsed, channel->gain_intervals);
  if (channel->gain_elapsed < channel->gain_intervals) channel->gain_elapsed++;
  channel->current_amplitude = TransducerArray_SmoothValue(
      channel->amplitude_start, channel->amplitude,
      channel->amplitude_elapsed, channel->amplitude_intervals);
  if (channel->amplitude_elapsed < channel->amplitude_intervals)
    channel->amplitude_elapsed++;
}

/**
 * @brief Load playback settings, smoothly retargeting an output already in motion.
 * @param channel Valid zero-based channel ID.
 * @param config Non-NULL validated playback settings.
 * @return None (void). Caller protects the state update against interrupts.
 * @note Preserve phase during playback/release; reset phase only from fully OFF.
 */
static void TransducerArray_LoadChannel(TransducerChannel channel,
                                        const TransducerPlayConfig *config)
{
  bool already_outputting = channels[channel].active || (channels[channel].gain != 0U);
  if (!already_outputting)
  {
    channels[channel].phase = 0U;
    channels[channel].current_amplitude = config->amplitude;
  }
  channels[channel].phase_increment = TransducerArray_FrequencyToPhaseIncrement(config->frequency_hz);
  channels[channel].samples_remaining = TransducerArray_DurationToSamples(config->duration_ms);
  channels[channel].amplitude_start = channels[channel].current_amplitude;
  channels[channel].amplitude_elapsed = 0U;
  channels[channel].amplitude_intervals = already_outputting ? SOFT_START_SAMPLES : 0U;
  channels[channel].amplitude = config->amplitude;
  channels[channel].ramp_intervals = 0U;
  channels[channel].ramp_elapsed = 0U;
  channels[channel].continuous = (config->duration_ms == TRANSDUCER_DURATION_CONTINUOUS);
  channels[channel].active = true;
  TransducerArray_SetGain(&channels[channel], SOFT_GAIN_FULL, SOFT_START_SAMPLES);
}

/* Keep sampling while playback or a soft-stop tail still produces output. */
static bool TransducerArray_AnyChannelActive(void)
{
  uint32_t channel;

  for (channel = 0U; channel < TRANSDUCER_CHANNEL_COUNT; channel++)
  {
    if (channels[channel].active || (channels[channel].gain != 0U)) return true;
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
    channels[channel] = (TransducerChannelState){0};
  }

  waveform_timer = sample_timer;
  stop_timer_after_transfer = false;
  underrun_count = 0U;

  initialized = false;
  pcm.state = TRANSDUCER_PCM_IDLE;
  pcm.head = pcm.tail = pcm.session = pcm.next_sequence = pcm.underruns = 0U;
#if TRANSDUCER_DAC_COUNT > 1U
  frame_busy = false;
  transfer_dac = 0U;
#endif
  for (uint32_t chip = 0U; chip < TRANSDUCER_DAC_COUNT; chip++)
  {
    status = MCP4728_Init(&dacs[chip], hi2c,
                         MCP4728_DEFAULT_ADDRESS + chip, ldac_port, ldac_pin);
    if (status != HAL_OK) return status;
  }
  initialized = true;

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
      !TransducerArray_ConfigIsValid(&config) || TransducerArray_PcmOwns(channel))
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
      !TransducerArray_ConfigIsValid(&config) || TransducerArray_PcmOwns(channel) || (duration_ms == 0U) ||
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
    uint32_t channel_mask)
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
        (!TransducerArray_ConfigIsValid(&configs[channel]) || TransducerArray_PcmOwns(channel)))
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

/* See transducer_array.h for purpose, arguments, and return value. */
HAL_StatusTypeDef TransducerArray_PlayOnly(
    const TransducerPlayConfig configs[TRANSDUCER_CHANNEL_COUNT],
    uint32_t channel_mask)
{
  uint32_t channel;
  uint32_t interrupt_state;

  if (!initialized || (configs == NULL) || (channel_mask == 0U) ||
      ((channel_mask & ~TRANSDUCER_CHANNEL_MASK_ALL) != 0U)) return HAL_ERROR;

  for (channel = 0U; channel < TRANSDUCER_CHANNEL_COUNT; channel++)
    if (((channel_mask & (1UL << channel)) != 0U) &&
        (!TransducerArray_ConfigIsValid(&configs[channel]) || TransducerArray_PcmOwns(channel))) return HAL_ERROR;

  interrupt_state = __get_PRIMASK();
  __disable_irq();
  for (channel = 0U; channel < TRANSDUCER_CHANNEL_COUNT; channel++)
  {
    if ((channel_mask & (1UL << channel)) != 0U)
      TransducerArray_LoadChannel(channel, &configs[channel]);
    else
    {
      TransducerArray_ReleaseChannel(&channels[channel]);
    }
  }
  stop_timer_after_transfer = false;
  if (interrupt_state == 0U) __enable_irq();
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
  TransducerArray_ReleaseChannel(&channels[channel]);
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
    TransducerArray_ReleaseChannel(&channels[channel]);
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

/**
 * @brief Run repeating A-B-C-B playback (returning to A) using the existing soft gain envelope.
 * @note Validate all three settings before changing outputs. Playback duration
 *   includes attack in the driver; reserve the release time from each total.
 */
static TransducerPlayConfig respiration_configs[3];
static bool respiration_active;
static uint32_t respiration_cycles, respiration_completed, respiration_zone, respiration_deadline;
HAL_StatusTypeDef respiration_loop(const TransducerPlayConfig configs[3], uint32_t cycles)
{
  if (!initialized || configs == NULL || TRANSDUCER_CHANNEL_COUNT < 3U) return HAL_ERROR;
  for (uint32_t i = 0; i < 3; i++)
    if (!TransducerArray_ConfigIsValid(&configs[i]) ||
        configs[i].duration_ms <= TRANSDUCER_SOFT_START_MS + TRANSDUCER_SOFT_STOP_MS ||
        configs[i].duration_ms > 600000U) return HAL_ERROR;
  for (uint32_t i = 0; i < 3; i++) respiration_configs[i] = configs[i];
  if (respiration_active) return HAL_OK;
  TransducerArray_StopAll();
  respiration_cycles = cycles;
  respiration_completed = respiration_zone = 0;
  respiration_deadline = HAL_GetTick() + TRANSDUCER_SOFT_STOP_MS + 1U;
  respiration_active = true;
  return HAL_OK;
}
void Respiration_Stop(void)
{
  respiration_active = false;
  TransducerArray_StopAll();
}
void Respiration_Poll(void)
{
  /* A is shared between successive round trips: A-B-C-B-A-B-C-B-A. */
  static const uint32_t sequence[] = {0U, 1U, 2U, 1U, 0U};
  if (!respiration_active || (int32_t)(HAL_GetTick() - respiration_deadline) < 0) return;
  if (respiration_zone == 5U) {
    /* The final A has finished. Share it with the next round trip. */
    respiration_zone = 1;
    if (respiration_cycles && ++respiration_completed >= respiration_cycles) {
      Respiration_Stop();
      return;
    }
  }
  uint32_t channel = sequence[respiration_zone];
  TransducerPlayConfig *config = &respiration_configs[channel];
  if (TransducerArray_PlayWithAmplitude(channel, config->frequency_hz,
      config->duration_ms - TRANSDUCER_SOFT_STOP_MS, config->amplitude) != HAL_OK) {
    Respiration_Stop();
    return;
  }
  respiration_deadline = HAL_GetTick() + config->duration_ms + 1U;
  respiration_zone++;
}


/* See transducer_array.h for PCM API arguments, returns and ownership rules. */
HAL_StatusTypeDef TransducerArray_PcmOpen(TransducerChannel channel, uint32_t session,
                                         uint32_t sample_rate)
{
  if (!TRANSDUCER_DEBUG_PCM || !initialized || (channel >= TRANSDUCER_COUNT) ||
      (session == 0U) || (sample_rate != TRANSDUCER_SAMPLE_RATE_HZ)) return HAL_ERROR;
  if ((pcm.state != TRANSDUCER_PCM_IDLE) || channels[channel].active ||
      (channels[channel].gain != 0U)) return HAL_BUSY;
  pcm.channel = channel;
  pcm.head = pcm.tail = pcm.next_sequence = pcm.underruns = 0U;
  pcm.session = session;
  pcm.last_sample = DAC_MID_SCALE;
  pcm.end_received = false;
  pcm.state = TRANSDUCER_PCM_READY;
  return HAL_OK;
}

HAL_StatusTypeDef TransducerArray_PcmPush(uint32_t session, uint32_t sequence,
                                         const uint16_t *samples, uint32_t count)
{
  if (!TRANSDUCER_DEBUG_PCM || (samples == NULL) || (count == 0U) ||
      (count > TRANSDUCER_PCM_BLOCK_SAMPLES) || (session != pcm.session) ||
      (sequence != pcm.next_sequence) ||
      pcm.end_received ||
      ((pcm.state != TRANSDUCER_PCM_READY) && (pcm.state != TRANSDUCER_PCM_RUNNING)) ||
      (count > TRANSDUCER_PCM_CAPACITY - (pcm.head - pcm.tail))) return HAL_ERROR;
  for (uint32_t i = 0U; i < count; i++)
    if ((samples[i] < DAC_MID_SCALE - TRANSDUCER_DEFAULT_AMPLITUDE) ||
        (samples[i] > DAC_MID_SCALE + TRANSDUCER_DEFAULT_AMPLITUDE)) return HAL_ERROR;
  uint32_t head = pcm.head;
  for (uint32_t i = 0U; i < count; i++)
    pcm.samples[(head + i) % TRANSDUCER_PCM_CAPACITY] = samples[i];
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  /* An ISR may have detected starvation while main copied the packet. */
  bool valid = (pcm.state == TRANSDUCER_PCM_READY) || (pcm.state == TRANSDUCER_PCM_RUNNING);
  if (valid)
  {
    pcm.head = head + count;
    pcm.next_sequence++;
  }
  if (mask == 0U) __enable_irq();
  return valid ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef TransducerArray_PcmStart(uint32_t session)
{
  if (!TRANSDUCER_DEBUG_PCM || (session != pcm.session) ||
      (pcm.state != TRANSDUCER_PCM_READY) || (pcm.head == pcm.tail)) return HAL_ERROR;
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  channels[pcm.channel] = (TransducerChannelState){0};
  channels[pcm.channel].active = true;
  channels[pcm.channel].continuous = true;
  TransducerArray_SetGain(&channels[pcm.channel], SOFT_GAIN_FULL, SOFT_START_SAMPLES);
  pcm.state = pcm.end_received ? TRANSDUCER_PCM_DRAINING : TRANSDUCER_PCM_RUNNING;
  stop_timer_after_transfer = false;
  if (mask == 0U) __enable_irq();
  HAL_StatusTypeDef result = TransducerArray_StartTimer();
  if (result != HAL_OK) TransducerArray_Stop(pcm.channel);
  return result;
}

HAL_StatusTypeDef TransducerArray_PcmEnd(uint32_t session)
{
  if ((session != pcm.session) || ((pcm.state != TRANSDUCER_PCM_RUNNING) &&
      (pcm.state != TRANSDUCER_PCM_READY))) return HAL_ERROR;
  pcm.end_received = true;
  if (pcm.state == TRANSDUCER_PCM_RUNNING) pcm.state = TRANSDUCER_PCM_DRAINING;
  return HAL_OK;
}

void TransducerArray_PcmStatus(TransducerPcmStatus *status)
{
  if (status == NULL) return;
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  *status = (TransducerPcmStatus){pcm.session, pcm.next_sequence,
      TRANSDUCER_PCM_CAPACITY - (pcm.head - pcm.tail), pcm.underruns,
      underrun_count, pcm.state};
  if (mask == 0U) __enable_irq();
}

HAL_StatusTypeDef TransducerArray_PcmStop(uint32_t session)
{
  if (!TRANSDUCER_DEBUG_PCM || (session != pcm.session)) return HAL_ERROR;
  if (pcm.state != TRANSDUCER_PCM_IDLE) TransducerArray_Stop(pcm.channel);
  return HAL_OK;
}

void TransducerArray_TimerCallback(TIM_HandleTypeDef *htim)
{
  /* Include unused physical pins on the last chip and always send them zero. */
  uint16_t samples[TRANSDUCER_DAC_COUNT * 4U] = {0U};
  bool any_active = false;
  uint32_t channel;
  HAL_StatusTypeDef status;

  if (!initialized || (htim != waveform_timer))
  {
    return;
  }

#if TRANSDUCER_DAC_COUNT > 1U
  if (frame_busy)
#else
  if (MCP4728_IsBusy(&dacs[0]))
#endif
  {
    underrun_count++;
    return;
  }

  for (channel = 0U; channel < TRANSDUCER_CHANNEL_COUNT; channel++)
  {
    if (channels[channel].active || (channels[channel].gain != 0U))
    {
      if (TransducerArray_PcmOwns(channel))
      {
        if (channels[channel].active)
        {
          if (pcm.tail != pcm.head)
          {
            pcm.last_sample = pcm.samples[pcm.tail % TRANSDUCER_PCM_CAPACITY];
            pcm.tail++;
          }
          else
          {
            if (pcm.state != TRANSDUCER_PCM_DRAINING)
            {
              pcm.underruns++;
              pcm.state = TRANSDUCER_PCM_UNDERRUN;
            }
            TransducerArray_ReleaseChannel(&channels[channel]);
          }
        }
        TransducerArray_AdvanceEnvelope(&channels[channel]);
        /* Direct received codes: no lookup table, GetSample(), or phase update.
         * The envelope only affects attack/release; full gain is bit-exact PCM. */
        samples[channel] = (uint16_t)(((uint32_t)pcm.last_sample *
                                      channels[channel].gain) / SOFT_GAIN_FULL);
        if (!channels[channel].active && (channels[channel].gain == 0U))
          pcm.state = TRANSDUCER_PCM_IDLE;
        any_active = true;
        continue;
      }
      if (channels[channel].active && (channels[channel].ramp_intervals != 0U))
      {
        int32_t delta = (int32_t)channels[channel].ramp_end_amplitude -
                        (int32_t)channels[channel].ramp_start_amplitude;
        channels[channel].amplitude = (uint16_t)(
            (int32_t)channels[channel].ramp_start_amplitude +
            ((int64_t)delta * channels[channel].ramp_elapsed) /
                channels[channel].ramp_intervals);
        channels[channel].ramp_elapsed++;
      }
      TransducerArray_AdvanceEnvelope(&channels[channel]);
      samples[channel] = TransducerArray_GetSample(&channels[channel]);
      channels[channel].phase += channels[channel].phase_increment;
      /* Include the final sample and release tail before stopping the timer. */
      any_active = true;

      if (channels[channel].active && !channels[channel].continuous)
      {
        if (channels[channel].samples_remaining > 0U)
          channels[channel].samples_remaining--;
        if (channels[channel].samples_remaining == 0U)
          TransducerArray_ReleaseChannel(&channels[channel]);
      }
    }
  }

  /* End with a zero frame instead of leaving a DC output. */
  if (!any_active)
  {
    for (channel = 0U; channel < TRANSDUCER_DAC_COUNT * 4U; channel++)
    {
      samples[channel] = 0U;
    }
  }

#if TRANSDUCER_DAC_COUNT > 1U
  for (channel = 0U; channel < TRANSDUCER_DAC_COUNT * 4U; channel++)
  {
    pending_frame[channel] = samples[channel];
  }
  transfer_dac = 0U;
  frame_busy = true;
  stop_timer_after_transfer = !any_active;
#endif

  /* Preserve the working driver's four-value write and completion path. */
  status = MCP4728_WriteABC_DMA(&dacs[0], samples[0], samples[1], samples[2], samples[3]);
  if (status == HAL_OK)
  {
    stop_timer_after_transfer = !any_active;
  }
  else
  {
#if TRANSDUCER_DAC_COUNT > 1U
    frame_busy = false;
#endif
    underrun_count++;
  }
}

void TransducerArray_I2CTxCompleteCallback(I2C_HandleTypeDef *hi2c)
{
#if TRANSDUCER_DAC_COUNT == 1U
  /* For one chip, use exactly the working driver's completion operation. */
  MCP4728_TxCompleteCallback(&dacs[0], hi2c);
#else
  if (!initialized || !frame_busy || (hi2c != dacs[0].hi2c)) return;

  /* Hold shared LDAC until all chips have received this frame. */
  MCP4728_CompleteTransfer(&dacs[transfer_dac], hi2c,
                           transfer_dac + 1U == TRANSDUCER_DAC_COUNT);
  transfer_dac++;
  if (transfer_dac < TRANSDUCER_DAC_COUNT)
  {
    uint16_t *values = &pending_frame[transfer_dac * 4U];
    if (MCP4728_WriteABC_DMA(&dacs[transfer_dac],
                             values[0], values[1], values[2], values[3]) != HAL_OK)
    {
      frame_busy = false;
      underrun_count++;
    }
    return;
  }
  frame_busy = false;
#endif

  if (initialized && (hi2c == dacs[0].hi2c) && stop_timer_after_transfer &&
      !TransducerArray_AnyChannelActive())
  {
    HAL_TIM_Base_Stop_IT(waveform_timer);
    stop_timer_after_transfer = false;
  }
}

void TransducerArray_I2CErrorCallback(I2C_HandleTypeDef *hi2c)
{
  for (uint32_t chip = 0U; chip < TRANSDUCER_DAC_COUNT; chip++)
  {
    MCP4728_ErrorCallback(&dacs[chip], hi2c);
  }
#if TRANSDUCER_DAC_COUNT > 1U
  if (initialized && (hi2c == dacs[0].hi2c)) frame_busy = false;
#endif
}
