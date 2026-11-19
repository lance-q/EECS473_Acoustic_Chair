#ifndef AIR_SENSOR_H
#define AIR_SENSOR_H
#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define AIR_CHANNELS 3U
/* Pillow pressure held when nobody is snoring. */
#define REST_PRESSURE_KPA 0.9f
/* Pressure held for as long as snoring is detected. */
#define SNORE_PRESSURE_KPA 1.0f
/* While snoring, only deflate if the pressure goes above this (safety limit). */
#define MAX_PRESSURE_KPA 1.2f
/* Act only when the averaged pressure is more than this away from the target. */
#define PRESSURE_DEADBAND_KPA 0.03f
/* Target must stay reached this long before the inflate valve closes. */
#define HIGH_PRESSURE_HOLD_MS 200U
/* Give up an inflation that never reaches target (leak or no air supply). */
#define INFLATE_TIMEOUT_MS 10000U
/* Short exhaust pulses step the pressure down without dumping the bladder. */
#define DEFLATE_PULSE_MS 1000U
#define PRESSURE_SETTLE_MS 1500U
#define PRESSURE_WINDOW_SAMPLES 5U
#define PRESSURE_STABLE_RANGE_KPA 0.05f
#define SENSOR_TIMEOUT_MS 1000U
/* Set each offset using its own sensor at atmospheric pressure. */
#define HX710_ATM_RAW_1 1089642L
#define HX710_ATM_RAW_2 1845000L
#define HX710_ATM_RAW_3 1978776L
#define HX710_COUNTS_PER_PA_1 710.0f
#define HX710_COUNTS_PER_PA_2 710.0f
#define HX710_COUNTS_PER_PA_3 710.0f

typedef enum { AIR_SETTLE, AIR_MEASURE, AIR_INFLATE, AIR_DEFLATE } AirState;
typedef struct {
    int32_t raw_adc;
    float pressure_kpa;
    AirState state;
    uint8_t fault;
} AirStatus;
void AirSensor_Init(void);
void AirControl_Init(void);
void AirControl_Update(void);
/* Call every loop: true holds SNORE_PRESSURE_KPA, false returns to REST_PRESSURE_KPA. */
void AirControl_SetSnoring(uint32_t channel, bool snoring);
const AirStatus *AirControl_Status(uint32_t channel);
#endif
