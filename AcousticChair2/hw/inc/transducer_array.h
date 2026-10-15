#ifndef TRANSDUCER_ARRAY_H
#define TRANSDUCER_ARRAY_H

#include "stm32l4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TRANSDUCER_SAMPLE_RATE_HZ       4000U
#define TRANSDUCER_MAX_FREQUENCY_HZ      500U
#define TRANSDUCER_MAX_AMPLITUDE_CODE   2047U
#define TRANSDUCER_DEFAULT_AMPLITUDE    500U
#define TRANSDUCER_DURATION_CONTINUOUS     0U

typedef enum
{
  TRANSDUCER_CHANNEL_A = 0,
  TRANSDUCER_CHANNEL_B,
  TRANSDUCER_CHANNEL_C,
  TRANSDUCER_CHANNEL_D,
  TRANSDUCER_CHANNEL_COUNT
} TransducerChannel;

typedef struct
{
  uint32_t frequency_hz;
  uint32_t duration_ms;
  uint16_t amplitude;
} TransducerPlayConfig;

HAL_StatusTypeDef TransducerArray_Init(I2C_HandleTypeDef *hi2c,
                                       TIM_HandleTypeDef *sample_timer,
                                       GPIO_TypeDef *ldac_port,
                                       uint16_t ldac_pin);

HAL_StatusTypeDef TransducerArray_Play(TransducerChannel channel,
                                       uint32_t frequency_hz,
                                       uint32_t duration_ms);

HAL_StatusTypeDef TransducerArray_PlayWithAmplitude(TransducerChannel channel,
                                                    uint32_t frequency_hz,
                                                    uint32_t duration_ms,
                                                    uint16_t amplitude);

HAL_StatusTypeDef TransducerArray_PlayTogether(
    const TransducerPlayConfig configs[TRANSDUCER_CHANNEL_COUNT],
    uint8_t channel_mask);

void TransducerArray_Stop(TransducerChannel channel);
void TransducerArray_StopAll(void);
bool TransducerArray_IsPlaying(TransducerChannel channel);

void TransducerArray_TimerCallback(TIM_HandleTypeDef *htim);
void TransducerArray_I2CTxCompleteCallback(I2C_HandleTypeDef *hi2c);
void TransducerArray_I2CErrorCallback(I2C_HandleTypeDef *hi2c);

#ifdef __cplusplus
}
#endif

#endif /* TRANSDUCER_ARRAY_H */
