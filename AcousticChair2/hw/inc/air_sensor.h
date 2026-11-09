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

// Hysteresis Inflation Control Thresholds
#define TARGET_PRESSURE_KPA     1.0f   // Stop inflating when pressure reaches this
#define REINFLATE_PRESSURE_KPA  0.8f   // Start inflating again when pressure drops to this

typedef struct {
    int32_t raw_adc;
    float gauge_pressure_pa;
    float gauge_pressure_kpa;
    float absolute_pressure_pa;
} AirSensorData_t;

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