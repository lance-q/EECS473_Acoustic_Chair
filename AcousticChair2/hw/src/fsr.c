#include "fsr.h"
#include <stdio.h>
#include <string.h>

static ADC_HandleTypeDef *fsr_hadc = NULL; //1015
static float filteredADC = 0.0f;
static float double_filtered_adc = 0.0f; 
static uint8_t filterInitialized = 0;

// === VELOCITY GUARD VARIABLES ===
#define VELOCITY_WINDOW 10 // 10 samples @ 50ms = 500ms history window
static float velocity_buffer[VELOCITY_WINDOW] = {0};
static uint8_t velocity_index = 0;
static float guarded_adc = 0.0f;
static float last_safe_adc = 0.0f;
// ================================

// === SLIDING WINDOW PEAK DETECTION VARIABLES ===
#define WINDOW_SIZE 21 // 21 samples @ 50ms = 1.05 second sliding window
static float sample_window[WINDOW_SIZE] = {0};
static uint8_t window_index = 0;

static uint32_t last_peak_time = 0;
static float current_bpm = 0.0f;
static uint8_t peak_detected_flag = 0;
// ===============================================

void FSR_Init(ADC_HandleTypeDef *hadc)
{
    fsr_hadc = hadc;
    filteredADC = 0.0f;
    double_filtered_adc = 0.0f;
    filterInitialized = 0;

    // Reset velocity guard buffer
    for (int i = 0; i < VELOCITY_WINDOW; i++)
    {
        velocity_buffer[i] = 0.0f;
    }
    velocity_index = 0;
    guarded_adc = 0.0f;
    last_safe_adc = 0.0f;

    // Reset sliding window buffer
    for (int i = 0; i < WINDOW_SIZE; i++)
    {
        sample_window[i] = 0.0f;
    }
    window_index = 0;

    last_peak_time = 0;
    current_bpm = 0.0f;
    peak_detected_flag = 0;
}

HAL_StatusTypeDef FSR_ReadSample(uint32_t *raw_adc, uint32_t *t_ms)
{
    if (fsr_hadc == NULL || raw_adc == NULL || t_ms == NULL)
    {
        return HAL_ERROR;
    }

    *raw_adc = 0;
    *t_ms = HAL_GetTick();

    HAL_StatusTypeDef status = HAL_ADC_Start(fsr_hadc);

    if (status != HAL_OK)
    {
        return status;
    }

    status = HAL_ADC_PollForConversion(fsr_hadc, 10);

    if (status == HAL_OK)
    {
        *raw_adc = HAL_ADC_GetValue(fsr_hadc);
    }

    HAL_StatusTypeDef stop_status = HAL_ADC_Stop(fsr_hadc);

    return (status == HAL_OK) ? stop_status : status;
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

    // Clear the peak flag at the start of every update loop 
    peak_detected_flag = 0;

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
        double_filtered_adc = (float)rawADC;
        guarded_adc = double_filtered_adc;
        last_safe_adc = double_filtered_adc;

        for (int i = 0; i < VELOCITY_WINDOW; i++)
        {
            velocity_buffer[i] = double_filtered_adc;
        }
        for (int i = 0; i < WINDOW_SIZE; i++)
        {
            sample_window[i] = double_filtered_adc;
        }
        filterInitialized = 1;
    }

    // === CASCADED EMA FILTER (2nd-Order Low-Pass) ===
    filteredADC = filteredADC + alpha * ((float)rawADC - filteredADC);
    double_filtered_adc = double_filtered_adc + alpha * (filteredADC - double_filtered_adc);
    // ===============================================

    // === MULTI-SAMPLE SLOPE VELOCITY GUARD ===
    // 1. Compare current filtered signal against what it was 500ms ago (10 ticks)
    float past_val = velocity_buffer[velocity_index];
    float total_delta = double_filtered_adc - past_val;

    guarded_adc = double_filtered_adc;

    // 2. If the change over 500ms is unnaturally steep (> 220 counts up or down), it's a movement spike/sag
    if (total_delta > 130.0f || total_delta < -130.0f)
    {
        // Clamp/hold the guarded signal at the last safe level to block the artifact
        guarded_adc = last_safe_adc;
    }
    else
    {
        last_safe_adc = double_filtered_adc;
    }

    // 3. Update velocity history buffer
    velocity_buffer[velocity_index] = double_filtered_adc;
    velocity_index = (velocity_index + 1) % VELOCITY_WINDOW;
    // ========================================

    // === SLIDING WINDOW LOCAL EXTREMA PEAK DETECTION (Using Guarded Signal) ===
    sample_window[window_index] = guarded_adc;
    window_index = (window_index + 1) % WINDOW_SIZE;

    uint8_t center_idx = (window_index + (WINDOW_SIZE / 2)) % WINDOW_SIZE;
    float center_val = sample_window[center_idx];

    uint8_t is_true_peak = 1;
    for (int i = 0; i < WINDOW_SIZE; i++)
    {
        if (i == center_idx) continue;
        
        if (sample_window[i] >= center_val)
        {
            is_true_peak = 0;
            break;
        }
    }

    if (is_true_peak)
    {
        uint32_t current_time = HAL_GetTick();

        if (last_peak_time == 0 || (current_time - last_peak_time) > 800)
        {
            if (last_peak_time != 0)
            {
                uint32_t interval_ms = current_time - last_peak_time;
                
                if (interval_ms < 15000)
                {
                    float instant_bpm = 60000.0f / (float)interval_ms;

                    if (current_bpm == 0.0f)
                    {
                        current_bpm = instant_bpm;
                    }
                    else
                    {
                        current_bpm = (0.7f * current_bpm) + (0.3f * instant_bpm);
                    }
                }
            }
            last_peak_time = current_time;
            peak_detected_flag = 1;
        }
    }
    // ====================================================

    // Calculate electrical & physical parameters using the guarded signal
    float voltage = (guarded_adc * FSR_VCC) / FSR_ADC_MAX;
    float r_fsr = 99999999.0f;
    float weight_g = 0.0f;

    if (guarded_adc > 0.0f && voltage > 0.001f)
    {
        r_fsr = FSR_R_FIXED * (FSR_VCC - voltage) / voltage;
        weight_g = 10000000.0f / r_fsr;
    }

    data->raw_adc = rawADC;
    data->filtered_adc = guarded_adc; // Output guarded signal to struct
    data->voltage = voltage;
    data->r_fsr = r_fsr;
    data->weight_g = weight_g;
}

void FSR_PrintData(UART_HandleTypeDef *huart, const FSR_Data_t *data)
{
    if (huart == NULL || data == NULL) return;

    // Pre-Guard value (raw double filtered) for comparison plotting
    int32_t pre_int = (int32_t)double_filtered_adc;
    int32_t pre_frac = (int32_t)((double_filtered_adc - pre_int) * 100);
    if (pre_frac < 0) pre_frac = -pre_frac;

    // Post-Guard value (clamped/protected signal)
    int32_t post_int = (int32_t)guarded_adc;
    int32_t post_frac = (int32_t)((guarded_adc - post_int) * 100);
    if (post_frac < 0) post_frac = -post_frac;

    int32_t bpm_int = (int32_t)current_bpm;
    int32_t bpm_frac = (int32_t)((current_bpm - bpm_int) * 10);
    if (bpm_frac < 0) bpm_frac = -bpm_frac;

    char msg[128];
    // Prints both PreGuard and PostGuard side-by-side on the Serial Plotter
    snprintf(msg, sizeof(msg),
             "PreGuard:%ld.%02ld PostGuard:%ld.%02ld BPM:%ld.%01ld Peak:%d MinLimit:2500 MaxLimit:3500\r\n",
             pre_int, pre_frac, post_int, post_frac, bpm_int, bpm_frac, peak_detected_flag);

    HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
}