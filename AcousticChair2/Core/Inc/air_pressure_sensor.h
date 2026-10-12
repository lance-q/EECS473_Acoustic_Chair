
#ifndef PRESSURE_SENSOR_H
#define PRESSURE_SENSOR_H

#include <stdint.h>
#include <stdbool.h>

#define NUM_AIR_PRESSURE_SENSORS 3

typedef struct {
    // Initialize all three pressure sensors
    bool (*init)(void);

    // Read pressure from sensor num (0, 1, 2)
    // Returns pressure in kPa
    bool (*read)(int num, float *pressure_kpa);

    // Read pressure from all three sensors
    // Returns pressure in kPa
    bool (*read_all)(float pressure_kpa[NUM_AIR_PRESSURE_SENSORS]);

    // Read raw ADC value from sensor num
    int32_t (*read_raw)(int num);

    // Check whether sensor num is ready for reading
    bool (*is_ready)(int num);

    // Calibrate zero-pressure offset for sensor num
    bool (*zero)(int num);

} AirPressureSensorInterface;

// Global interface instance
extern const AirPressureSensorInterface air_pressure_sensor;

#endif
