#ifndef INC_AIR_SENSOR_H_
#define INC_AIR_SENSOR_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

// Calibration parameters
#define HX710_ATM_RAW         1845000L
#define HX710_COUNTS_PER_PA   710.0f
#define HX710_ATM_PRESSURE_PA 101325.0f

// Initial experimental settings; tune using closed-valve measurements.
#define DEFLATE_PULSE_MS          2000U
#define PRESSURE_SETTLE_MS        100U
#define PRESSURE_WINDOW_SAMPLES   5U
#define PRESSURE_STABLE_RANGE_KPA 0.05f

// Require consecutive qualifying measurements for these durations.
#define HIGH_PRESSURE_HOLD_MS 200U
#define LOW_PRESSURE_HOLD_MS  200U
#define HOLD_SAMPLE_MS        50U

// Hysteresis Inflation Control Thresholds
#define TARGET_PRESSURE_KPA     1.0f   // Stop inflating when pressure reaches this
#define REINFLATE_PRESSURE_KPA  0.84f   // Start inflating again when pressure drops to this

typedef struct {
    int32_t raw_adc;
    float gauge_pressure_pa;
    float gauge_pressure_kpa;
    float absolute_pressure_pa;
} AirSensorData_t;

// Call Update repeatedly; it uses blocking sensor reads and delays.
void AirControl_Init(void);
void AirControl_Update(void);
void AirSensor_Init(void);
bool AirSensor_ReadRaw(int32_t *result);
bool AirSensor_Process(AirSensorData_t *data);

// Solenoid Control Functions
void InflateValve_Open(void);
void InflateValve_Close(void);
void DeflateValve_Open(void);
void DeflateValve_Close(void);

#ifdef __cplusplus
}
#endif

#endif /* INC_AIR_SENSOR_H_ */