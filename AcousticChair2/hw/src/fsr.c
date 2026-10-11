#include "fsr.h"
#include <stdio.h>
#include <string.h>

static ADC_HandleTypeDef *fsr_hadc = NULL;
static float filteredADC = 0.0f;
static uint8_t filterInitialized = 0;

void FSR_Init(ADC_HandleTypeDef *hadc)
{
    fsr_hadc = hadc;
    filteredADC = 0.0f;
    filterInitialized = 0;
}

static uint32_t FSR_ReadRawADC(void)
{
    if (fsr_hadc == NULL) return 0;

    HAL_ADC_Start(fsr_hadc);
    if (HAL_ADC_PollForConversion(fsr_hadc, 10) == HAL_OK)
    {
        uint32_t val = HAL_ADC_GetValue(fsr_hadc);
        HAL_ADC_Stop(fsr_hadc);
        return val;
    }
    HAL_ADC_Stop(fsr_hadc);
    return 0;
}

void FSR_Update(FSR_Data_t *data)
{
    if (data == NULL) return;

    uint32_t rawADC = FSR_ReadRawADC();

    // Noise threshold for 12-bit ADC
    if (rawADC < 20)
    {
        rawADC = 0;
    }

    // Precompute low-pass filter alpha
    float RC = 1.0f / (2.0f * 3.14159265f * FSR_FC);
    float alpha = FSR_DT / (RC + FSR_DT);

    // First sample initialization
    if (!filterInitialized)
    {
        filteredADC = (float)rawADC;
        filterInitialized = 1;
    }

    // Exponential Moving Average Filter
    filteredADC = filteredADC + alpha * ((float)rawADC - filteredADC);

    // Calculate electrical & physical parameters
    float voltage = (filteredADC * FSR_VCC) / FSR_ADC_MAX;
    float r_fsr = 99999999.0f;
    float weight_g = 0.0f;

    if (filteredADC > 0.0f && voltage > 0.001f)
    {
        r_fsr = FSR_R_FIXED * (FSR_VCC - voltage) / voltage;
        weight_g = 10000000.0f / r_fsr;
    }

    // Populate output data structure
    data->raw_adc = rawADC;
    data->filtered_adc = filteredADC;
    data->voltage = voltage;
    data->r_fsr = r_fsr;
    data->weight_g = weight_g;
}

void FSR_PrintData(UART_HandleTypeDef *huart, const FSR_Data_t *data)
{
    if (huart == NULL || data == NULL) return;

    // Convert floats to integer/fractional parts for safe bare-metal printf
    int32_t filt_int = (int32_t)data->filtered_adc;
    int32_t filt_frac = (int32_t)((data->filtered_adc - filt_int) * 100);
    if (filt_frac < 0) filt_frac = -filt_frac;

    int32_t volt_int = (int32_t)data->voltage;
    int32_t volt_frac = (int32_t)((data->voltage - volt_int) * 1000);
    if (volt_frac < 0) volt_frac = -volt_frac;

    int32_t weight_int = (int32_t)data->weight_g;
    int32_t weight_frac = (int32_t)((data->weight_g - weight_int) * 100);
    if (weight_frac < 0) weight_frac = -weight_frac;

    char msg[128];
    snprintf(msg, sizeof(msg),
             "RawADC:%lu FilteredADC:%ld.%02ld Voltage:%ld.%03ld Weight_g:%ld.%02ld\r\n",
             data->raw_adc, filt_int, filt_frac, volt_int, volt_frac, weight_int, weight_frac);

    HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
}