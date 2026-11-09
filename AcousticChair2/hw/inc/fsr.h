#ifndef FSR_H
#define FSR_H

#include "stm32l4xx_hal.h"
#include <stdint.h>


// Configuration constants
#define FSR_VCC          3.3f
#define FSR_R_FIXED      5600.0f  // 22k fixed resistor
#define FSR_ADC_MAX      4095.0f   // 12-bit ADC max value
#define FSR_DT           0.05f     // 50 ms loop interval
#define FSR_FC           0.7f      // 0.7 Hz cutoff frequency

// Data structure to hold parsed FSR sensor metrics
typedef struct {
    uint32_t raw_adc;
    float filtered_adc;
    float voltage;
    float r_fsr;
    float weight_g;
} FSR_Data_t;

// Public interface functions
void FSR_Init(ADC_HandleTypeDef *hadc);
void FSR_Update(FSR_Data_t *data);
void FSR_PrintData(UART_HandleTypeDef *huart, const FSR_Data_t *data);
HAL_StatusTypeDef FSR_ReadSample(uint32_t *raw_adc, uint32_t *t_ms);

#endif // FSR_H