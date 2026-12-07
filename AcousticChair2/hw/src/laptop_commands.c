#include "laptop_commands.h"
#include "transducer_array.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The GUI calls outputs "zones" and numbers them from 1. The waveform API
 * numbers the same independently driven outputs from 0. Settings are remembered
 * separately so SET_ZONE never starts a stopped output. */
static TransducerPlayConfig settings[TRANSDUCER_COUNT];
static bool settings_ready;

/* LaptopCommands_Init():
 * See laptop_commands.h for purpose, arguments, and return value. */
void LaptopCommands_Init(void)
{
  for (uint32_t channel = 0U; channel < TRANSDUCER_COUNT; channel++)
  {
    settings[channel].frequency_hz =
        TRANSDUCER_MAX_FREQUENCY_HZ < 50U ? TRANSDUCER_MAX_FREQUENCY_HZ : 50U;
    settings[channel].duration_ms = TRANSDUCER_DURATION_CONTINUOUS;
    settings[channel].amplitude = 0U;
  }
  settings_ready = true;
}

/**
 * @brief Parse an unsigned decimal integer and reject malformed or overflowing input.
 *
 * @param token Non-NULL NUL-terminated field; signs, empty fields, and trailing characters
 *   are invalid.
 * @param value Non-NULL destination; written only when parsing succeeds.
 * @return true if token is an integer in 0..UINT32_MAX; false otherwise.
 */
static bool ParseUnsigned(const char *token, uint32_t *value)
{
  char *end;
  unsigned long parsed;
  if ((*token < '0') || (*token > '9')) return false;
  errno = 0;
  parsed = strtoul(token, &end, 10);
  if ((errno == ERANGE) || (*end != '\0') || (parsed > UINT32_MAX)) return false;
  *value = (uint32_t)parsed;
  return true;
}

/**
 * @brief Split a writable command on commas while preserving empty fields for validation.
 *
 * @param line Non-NULL NUL-terminated text; commas are replaced by NUL bytes.
 * @param fields Non-NULL array receiving pointers into line; no text is copied.
 * @param capacity Maximum number of pointers fields can hold.
 * @return Number of fields, or zero if capacity is insufficient; line may already be partially
 *   split.
 */
static size_t SplitFields(char *line, char *fields[], size_t capacity)
{
  size_t count = 0U;
  for (;;)
  {
    char *comma;
    if (count == capacity) return 0U;
    fields[count++] = line;
    comma = strchr(line, ',');
    if (comma == NULL) return count;
    *comma = '\0';
    line = comma + 1;
  }
}

/**
 * @brief Store settings; a running output updates immediately, a stopped output stays OFF.
 *
 * @param channel Zero-based output ID, from 0 to TRANSDUCER_COUNT - 1.
 * @param frequency Frequency in Hz, from 1 to TRANSDUCER_MAX_FREQUENCY_HZ.
 * @param percent Peak amplitude, 0..100%; 100% is the working 500-code default.
 * @return HAL_OK on success; HAL_ERROR for invalid frequency/amplitude or a failed
 *   running-output update.
 * @note Caller validates the channel. A stopped output stays OFF; a running output keeps its
 *   phase and smoothly adopts the requested amplitude.
 */
static HAL_StatusTypeDef SetZone(uint32_t channel, uint32_t frequency,
                                  uint32_t percent)
{
  TransducerPlayConfig config;
  if ((frequency == 0U) || (frequency > TRANSDUCER_MAX_FREQUENCY_HZ) ||
      (percent > 100U)) return HAL_ERROR;
  config.frequency_hz = frequency;
  config.duration_ms = TRANSDUCER_DURATION_CONTINUOUS;
  config.amplitude = (uint16_t)((percent * TRANSDUCER_DEFAULT_AMPLITUDE + 50U) / 100U);
  if (TransducerArray_IsPlaying(channel) &&
      (TransducerArray_PlayWithAmplitude(channel, frequency, config.duration_ms,
                                         config.amplitude) != HAL_OK)) return HAL_ERROR;
  settings[channel] = config;
  return HAL_OK;
}

/* LaptopCommands_Execute():
 * See laptop_commands.h for purpose, arguments, and return value. */
void LaptopCommands_Execute(char *line, char *reply, size_t reply_size)
{
  char *fields[17];
  uint32_t values[16];
  size_t count;
  uint32_t channel;
  HAL_StatusTypeDef result = HAL_ERROR;

  if ((reply == NULL) || (reply_size == 0U)) return;
  snprintf(reply, reply_size, "ERR command\n");
  if (line == NULL) return;
  if (!settings_ready) LaptopCommands_Init();
  count = SplitFields(line, fields, sizeof(fields) / sizeof(fields[0]));
  if (count == 0U) return;
  if ((count == 1U) && (strcmp(fields[0], "GUIDE_INFO") == 0))
  {
    snprintf(reply, reply_size, "GUIDE_INFO,1,1500\n");
    return;
  }
  if ((count == 1U) && (strcmp(fields[0], "INFO") == 0))
  {
    snprintf(reply, reply_size, "INFO,%lu,%lu,%lu,%u\n",
             (unsigned long)TRANSDUCER_COUNT,
             (unsigned long)TRANSDUCER_SAMPLE_RATE_HZ,
             (unsigned long)TRANSDUCER_MAX_FREQUENCY_HZ,
             TRANSDUCER_DEFAULT_AMPLITUDE);
    return;
  }
  if ((count == 1U) && (strcmp(fields[0], "GET_STATUS") == 0))
  {
    uint32_t active_mask = 0U;
    for (uint32_t i = 0U; i < TRANSDUCER_COUNT; i++)
      if (TransducerArray_IsPlaying(i)) active_mask |= 1UL << i;
    snprintf(reply, reply_size, "STATE,%lu,%lu\n",
             (unsigned long)TRANSDUCER_COUNT, (unsigned long)active_mask);
    return;
  }
  if ((count == 1U) && (strcmp(fields[0], "STOP_ALL") == 0))
  {
    Respiration_Stop();
    snprintf(reply, reply_size, "OK\n");
    return;
  }
  if (count < 2U) return;
  for (size_t i = 1U; i < count; i++)
    if (!ParseUnsigned(fields[i], &values[i - 1U])) return;

  /* Independent capability probe leaves the existing INFO format compatible.
   * GUIDE_START,freq,percent,period_ms,inhale_percent,reverse,phase_milli
   * GUIDE_UPDATE,period_ms,inhale_percent,percent,phase_milli (1000 = no correction) */
  if ((count == 7U) && (strcmp(fields[0], "GUIDE_START") == 0))
  {
    if (values[4] > 1U) return;
    result = Guide_Start(values[0], values[1], values[2], values[3], values[4] != 0U, values[5]);
    snprintf(reply, reply_size, result == HAL_OK ? "GUIDE,ACTIVE\n" : "ERR guide\n");
    return;
  }
  if ((count == 5U) && (strcmp(fields[0], "GUIDE_UPDATE") == 0))
  {
    result = Guide_Update(values[0], values[1], values[2], values[3]);
    snprintf(reply, reply_size, result == HAL_OK ? "GUIDE,ACTIVE\n" : "ERR guide\n");
    return;
  }

  /* A running guide owns the whole array. Explicit starts/stops below switch
   * modes; stale manual setting packets cannot override its envelopes. */
  if (Guide_IsActive() && strcmp(fields[0], "SET_ZONE") == 0)
  {
    snprintf(reply, reply_size, "ERR guide owns outputs\n");
    return;
  }

  /* RESP_START,<freq,amp%,ms> x RESPIRATION_ZONE_COUNT, ordered A-D.
   * amp% is 0..100 of the default code; ms is the whole fade-in + fade-out. */
  if ((count == 1U + 3U * RESPIRATION_ZONE_COUNT) && (strcmp(fields[0], "RESP_START") == 0))
  {
    TransducerPlayConfig configs[RESPIRATION_ZONE_COUNT];
    for (uint32_t i = 0; i < RESPIRATION_ZONE_COUNT; i++) {
      if (values[i * 3 + 1] > 100U) return;
      configs[i].frequency_hz = values[i * 3];
      configs[i].amplitude = (uint16_t)((values[i * 3 + 1] * TRANSDUCER_DEFAULT_AMPLITUDE + 50U) / 100U);
      configs[i].duration_ms = values[i * 3 + 2];
    }
    result = respiration_loop(configs, 0);
    snprintf(reply, reply_size, result == HAL_OK ? "OK\n" : "ERR command\n");
    return;
  }
  if (strcmp(fields[0], "START_ALL") == 0)
  {
    uint32_t mask = 0U;
    for (size_t i = 0U; i < count - 1U; i++)
    {
      uint32_t bit;
      if ((values[i] == 0U) || (values[i] > TRANSDUCER_COUNT)) return;
      bit = 1UL << (values[i] - 1U);
      if ((mask & bit) != 0U) return;
      mask |= bit;
    }
    Respiration_Stop();
    result = TransducerArray_PlayOnly(settings, mask);
  }
  else
  {
    if ((values[0] == 0U) || (values[0] > TRANSDUCER_COUNT)) return;
    channel = values[0] - 1U;
    if ((count == 4U) && (strcmp(fields[0], "SET_ZONE") == 0))
      result = SetZone(channel, values[1], values[2]);
    else if ((count == 2U) && (strcmp(fields[0], "START") == 0))
    {
      Respiration_Stop();
      result = TransducerArray_PlayTogether(settings, 1UL << channel);
    }
    else if ((count == 2U) && (strcmp(fields[0], "STOP") == 0))
    {
      Respiration_Stop();
      TransducerArray_Stop(channel);
      result = HAL_OK;
    }
    else if ((count == 2U) && (strcmp(fields[0], "STATUS") == 0))
    {
      snprintf(reply, reply_size, "STATUS,%lu,%s\n", (unsigned long)values[0],
               TransducerArray_IsPlaying(channel) ? "ON" : "OFF");
      return;
    }
  }
  snprintf(reply, reply_size, result == HAL_OK ? "OK\n" : "ERR command\n");
}
