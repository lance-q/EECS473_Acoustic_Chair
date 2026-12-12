#ifndef FSR_H
#define FSR_H
#include "stm32l4xx_hal.h"
#include <stdint.h>

//Sampling
#define FSR_SAMPLE_RATE_HZ 120U

#define FSR_INTERVAL_MIN_MS 5U
#define FSR_INTERVAL_MAX_MS 12U
//ADC hardware oversampling, suppresses high-frequency switching noise from the transducer power stage. 
#ifndef FSR_OVERSAMPLING
#define FSR_OVERSAMPLING 64U
#endif


// Signal Processing. when a filtered reading that differs from its history 0.5s ago by more than the threthold
// is seen as movement
#define FSR_HISTORY_SAMPLES (FSR_SAMPLE_RATE_HZ / 2U)
#define FSR_MOVEMENT_THRESHOLD 130.0f
// Peak detection: if the filtered signal has risen at least 5 counts above the preceding trough 
// and then fallen at least 5 counts below the peak. 
#define FSR_PEAK_PROMINENCE 5.0f
//A peak must be confirmed within this time, otherwise it is discarded
#define FSR_PEAK_MAX_DELAY_MS 2500U

#define FSR_PEAK_MIN_INTERVAL_MS 800U

#define FSR_PRESENCE_MIN 200.0f // below this threshold means no seat. 


void FSR_Init(ADC_HandleTypeDef *hadc);

HAL_StatusTypeDef FSR_ReadRaw(unsigned channel, uint16_t *raw);
void FSR_CaptureAndSend(UART_HandleTypeDef *uart, uint32_t seq); // Process the signals

#define FSR_CHANNELS 2U
#define FSR_L_ADC_CHANNEL ADC_CHANNEL_12    
#define FSR_R_ADC_CHANNEL ADC_CHANNEL_16    

#endif


