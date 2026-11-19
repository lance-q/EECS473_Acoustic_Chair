#ifndef FSR_H
#define FSR_H
#include "stm32l4xx_hal.h"
#include <stdint.h>

#define FSR_SAMPLE_RATE_HZ 120U
#define FSR_INTERVAL_MIN_MS 5U
#define FSR_INTERVAL_MAX_MS 12U
#define FSR_HISTORY_SAMPLES (FSR_SAMPLE_RATE_HZ / 2U)
#define FSR_MOVEMENT_THRESHOLD 130.0f
/* Peak detection (hysteresis): a peak is reported once the filtered signal has
 * risen at least FSR_PEAK_PROMINENCE counts from the preceding trough and then
 * fallen at least FSR_PEAK_PROMINENCE counts below the peak. The drop is
 * measured to the actual troughs, not within a fixed time window, so slow and
 * shallow breaths are found as well as fast ones. */
#define FSR_PEAK_PROMINENCE 5.0f
/* A peak must be confirmed within this time, otherwise it is discarded rather
 * than reported late (e.g. a breath hold). The laptop's DETECTOR_LOOKAHEAD_S
 * in fsr_mcu_view.py must be at least this long. */
#define FSR_PEAK_MAX_DELAY_MS 2500U
/* Minimum time between two peaks of one sensor. */
#define FSR_PEAK_MIN_INTERVAL_MS 800U
/* Filtered readings below this are treated as an empty seat: no peaks. */
#define FSR_PRESENCE_MIN 200.0f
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
