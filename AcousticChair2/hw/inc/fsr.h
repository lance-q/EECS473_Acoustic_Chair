#ifndef FSR_H
#define FSR_H
#include "stm32l4xx_hal.h"
#include <stdint.h>

#define FSR_SAMPLE_RATE_HZ 120U
#define FSR_INTERVAL_MIN_MS 5U
#define FSR_INTERVAL_MAX_MS 12U
#define FSR_HISTORY_SAMPLES (FSR_SAMPLE_RATE_HZ / 2U)
#define FSR_PEAK_RADIUS_SAMPLES (FSR_SAMPLE_RATE_HZ / 2U)
#define FSR_PEAK_WINDOW_SAMPLES (2U * FSR_PEAK_RADIUS_SAMPLES + 1U)
#define FSR_MOVEMENT_THRESHOLD 130.0f
/* Minimum filtered peak rise on each side, in ADC counts. */
#define FSR_MIN_LOCAL_HEIGHT 5.0f
/* Coefficients in fsr.c are fixed at 120 Hz sampling, 0.4 Hz cutoff, order 4. */
void FSR_Init(ADC_HandleTypeDef *hadc);
void FSR_CaptureAndSend(UART_HandleTypeDef *uart, uint32_t seq);

#endif
