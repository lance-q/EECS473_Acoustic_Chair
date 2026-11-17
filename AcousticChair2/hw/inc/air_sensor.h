#ifndef AIR_SENSOR_H
#define AIR_SENSOR_H
#include "main.h"
#include <stdint.h>

#define AIR_CHANNELS 3U
#define TARGET_PRESSURE_KPA 1.0f
#define REINFLATE_PRESSURE_KPA 0.8f
#define HIGH_PRESSURE_HOLD_MS 200U
#define LOW_PRESSURE_HOLD_MS 200U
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

typedef enum { AIR_SETTLE, AIR_MEASURE, AIR_INFLATE, AIR_DEFLATE, AIR_LOW_CONFIRM } AirState;
typedef struct {
    int32_t raw_adc;
    float pressure_kpa;
    AirState state;
    uint8_t fault;
} AirStatus;
void AirSensor_Init(void);
void AirControl_Init(void);
void AirControl_Update(void);
void AirControl_TriggerChannel(uint32_t channel);
const AirStatus *AirControl_Status(uint32_t channel);
#endif
