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
/* ADC hardware oversampling: each reading is the average of FSR_OVERSAMPLING
 * conversions, which suppresses high-frequency switching noise from the
 * transducer power stage. Allowed: 0 (off), 16, 64. The result stays on the
 * 12-bit scale, so thresholds and filters are unchanged. 64 takes about
 * 0.52 ms per channel; 256 would not fit in the 120 Hz period together with
 * the blocking UART frame. */
#ifndef FSR_OVERSAMPLING
#define FSR_OVERSAMPLING 64U
#endif
/* Coefficients in fsr.c are fixed at 120 Hz sampling, 0.4 Hz cutoff, order 4. */
void FSR_Init(ADC_HandleTypeDef *hadc);
void FSR_CaptureAndSend(UART_HandleTypeDef *uart, uint32_t seq);

#endif
