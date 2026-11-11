#ifndef FSR_H
#define FSR_H
#include "stm32l4xx_hal.h"
#include <stdint.h>
#define FSR_MOVEMENT_THRESHOLD 130.0f
#define FSR_MIN_LOCAL_HEIGHT 1.4f
/* Coefficients in fsr.c are fixed at 20 Hz sampling, 0.4 Hz cutoff, order 4. */
void FSR_Init(ADC_HandleTypeDef *hadc);
void FSR_CaptureAndSend(UART_HandleTypeDef *uart, uint32_t seq);

#endif
