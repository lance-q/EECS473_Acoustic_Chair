#ifndef AIR_SENSOR_H
#define AIR_SENSOR_H
#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define AIR_CHANNELS 3U

// 1 = calibration: the controller never runs, so every valve stays closed, and the log
//     prints the averaged raw ADC value of each channel once per second (CSV lines
//     starting with "CAL", see AirControl_Update). kPa and the 710 scale are not used.
// 0 = normal pressure control.
#define AIR_CALIBRATION_MODE 0

// 1 = snore-driven: INIT -> INFLATE when snoring starts, HOLD -> DEFLATE when it stops.
// 0 = timed, no snore signal: INFLATE as soon as INIT has its baseline,
//     HOLD for HOLD_DURATION_MS, then DEFLATE, then INIT again (repeats).
#define AIR_SNORE_TRIGGER 0
#define HOLD_DURATION_MS 10000U         // HOLD length when AIR_SNORE_TRIGGER == 0

// Safety limits are relative (raw rise above a reference), so a sensor that drifts upward does not trigger them.
#define MAX_RISE_KPA 0.2f               // INFLATE stops (-> HOLD) once raw is this far above zero_for_init.
#define INFLATE_TIMEOUT_MS 10000U       // Safety: INFLATE never lasts longer than this (-> ABORT -> INIT).

#define INIT_SETTLE_MS 1500U            // INIT: wait this long after entering before recording the baseline.
#define ZERO_SAMPLES 8U                 // INIT: number of raw samples averaged into the baseline (~0.8 s at 10 Hz).
#define INFLATE_DELTA_KPA 0.1f          // INFLATE: default delta, stop once raw = zero_for_init + diff + delta.
                                        //          Change at run time with AirControl_SetInflateDelta().
// DEFLATE: after snoring stops, the deflate valve stays open as long as the last INFLATE took (inflate_ms).

#define SENSOR_TIMEOUT_MS 1000U         // No reading from a sensor for this long -> fault (-> ABORT -> INIT).

#define HX710_ATM_RAW_1 1089642L        // Set each offset using its own sensor at atmospheric pressure.
#define HX710_ATM_RAW_2 -1222551L
#define HX710_ATM_RAW_3 -753765L

#define HX710_COUNTS_PER_PA_1 710.0f
#define HX710_COUNTS_PER_PA_2 710.0f
#define HX710_COUNTS_PER_PA_3 710.0f

// Startup sequence, run once by AirControl_Init()/AirControl_Update() before the cycle starts.
#define INITIAL_VALVE_INFLATE_DURATION 3000U    // 1. all inflate valves open this long
#define INITIAL_USER_WAIT_DURATION 5000U       // 2. all valves closed while the user lies down
#define INITIAL_VALVE_DEFLATE_DURATION 1000U    // 3. all deflate valves open this long
#define INITIAL_MAX_RISE_KPA 1.2f               // a channel stops its startup inflation early once raw is
                                                // this far above its first reading of the startup

// Per-channel cycle: INIT -> INFLATE -> HOLD -> DEFLATE -> INIT -> ...
// INFLATE timeout or sensor fault in any state: -> ABORT -> INIT
typedef enum {
    AIR_INIT,       // valves closed
    AIR_INFLATE,    // inflate valve open
    AIR_HOLD,       // valves closed
    AIR_DEFLATE,    // deflate valve open for inflate_ms
    AIR_ABORT       // cycle aborted (INFLATE timeout or sensor fault): deflate valve open
                    // long enough to let out what this cycle put in, then INIT
} AirState;

typedef struct {
    int32_t raw_adc;
    float pressure_kpa;
    AirState state;
    uint8_t fault;
} AirStatus;

void AirSensor_Init(void);
void AirControl_Init(void);              // non-blocking: starts the startup sequence
void AirControl_Update(void);
void AirControl_SetSnoring(uint32_t channel, bool snoring); // AIR_SNORE_TRIGGER = 1 only. true: INIT -> INFLATE; false: HOLD -> DEFLATE
const AirStatus *AirControl_Status(uint32_t channel);
bool AirControl_StartupDone(void);       // true once the startup sequence has finished
bool AirControl_SetInflateDelta(float kpa); // delta for the next INFLATEs; false if not 0 < kpa < MAX_RISE_KPA
float AirControl_GetInflateDelta(void);


#endif
