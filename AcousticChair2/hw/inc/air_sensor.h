#ifndef AIR_SENSOR_H
#define AIR_SENSOR_H
#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define AIR_CHANNELS 3U

// Two sensor-1 cycles per boot; all other valves stay closed in this mode.
#define AIR_RELATIVE_TEST_MODE 1
#define AIR_TEST_START_DELAY_MS 10000U
#define AIR_TEST_DELTA_KPA 0.15f
#define AIR_TEST_HOLD_MS 3000U
#define AIR_TEST_CYCLES 2U
#define AIR_TEST_REPEAT_DELAY_MS 5000U
#define AIR_TEST_STABLE_TIMEOUT_MS 15000U
#define AIR_TEST_CYCLE_TIMEOUT_MS 120000U



// 1 = calibration: the controller never runs, so every valve stays closed, and the log
//     prints the averaged raw ADC value of each channel once per second (CSV lines
//     starting with "CAL", see AirControl_Update). kPa and the 710 scale are not used.
// 0 = normal pressure control.
#define AIR_CALIBRATION_MODE 0

#if AIR_RELATIVE_TEST_MODE && AIR_CALIBRATION_MODE
#error "Relative test mode and calibration mode cannot run together"
#endif

#define REST_PRESSURE_KPA 0.9f          // Pillow pressure held when nobody is snoring.
#define SNORE_PRESSURE_KPA 1.0f         // Pressure held for as long as snoring is detected.
#define MAX_PRESSURE_KPA 1.2f           // While snoring, only deflate if the pressure goes above this (safety limit).
#define PRESSURE_DEADBAND_KPA 0.03f     // Act only when the averaged pressure is more than this away from the target.

#define HIGH_PRESSURE_HOLD_MS 200U      // Target must stay reached this long before the inflate valve closes.
#define INFLATE_TIMEOUT_MS 10000U       // Give up an inflation that never reaches target (leak or no air supply).
#define DEFLATE_PULSE_MS 2000U          // Maximum exhaust pulse; the final pulse uses the remaining time.
#define PRESSURE_SETTLE_MS 1000U

#define PRESSURE_WINDOW_SAMPLES 5U
#define PRESSURE_STABLE_RANGE_KPA 0.05f
#define SENSOR_TIMEOUT_MS 1000U

#define HX710_ATM_RAW_1 1089642L        // Set each offset using its own sensor at atmospheric pressure.
#define HX710_ATM_RAW_2 1845000L
#define HX710_ATM_RAW_3 1978776L

#define HX710_COUNTS_PER_PA_1 710.0f
#define HX710_COUNTS_PER_PA_2 710.0f
#define HX710_COUNTS_PER_PA_3 710.0f

typedef enum {
    AIR_SETTLE,
    AIR_MEASURE,
    AIR_INFLATE,
    AIR_DEFLATE
} AirState;

typedef struct {
    int32_t raw_adc;
    float pressure_kpa;
    AirState state;
    uint8_t fault;
} AirStatus;

void AirSensor_Init(void);
void AirControl_Init(void);
void AirControl_Update(void);
void AirControl_SetSnoring(uint32_t channel, bool snoring); // Call every loop: true holds SNORE_PRESSURE_KPA, false returns to REST_PRESSURE_KPA.
const AirStatus *AirControl_Status(uint32_t channel);


#endif
