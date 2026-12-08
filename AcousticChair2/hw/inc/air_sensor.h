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

// 1 = snore-driven, one bladder at a time (snore flags from AirControl_SetSnoreSide()):
//       left only -> channel 0, right only -> channel 2, both sides -> channel 0 (channel 1 is never used).
//       The chosen channel goes INIT -> INFLATE -> HOLD. HOLD lasts until the side(s) that started
//       the cycle stop snoring (left only: left, right only: right, both: both sides), then
//       DEFLATE -> STABILIZE -> INIT. No other channel may start until that channel is back in INIT.
// 0 = timed, no snore signal: INFLATE as soon as INIT has its baseline,
//     HOLD for HOLD_DURATION_MS, then DEFLATE, then INIT again (repeats).
#define AIR_SNORE_TRIGGER 1
#define HOLD_DURATION_MS 10000U         // HOLD length when AIR_SNORE_TRIGGER == 0

// Safety limits are relative (raw rise above a reference), so a sensor that drifts upward does not trigger them.
#define MAX_RISE_KPA 0.2f               // INFLATE stops (-> HOLD) once raw is this far above the raw at the start of INFLATE.
#define INFLATE_TIMEOUT_MS 20000U       // Safety: the inflate valve is never open longer than this (-> ABORT -> INIT).

#define STABILIZE_MS 5000U              // STABILIZE: valves closed this long after DEFLATE, before INIT.
#define INIT_SETTLE_MS 5000U            // INIT: how long INIT lasts (from entering it) before INFLATE may start.
#define ZERO_SAMPLES 8U                 // INIT: raw samples averaged into zero_for_init right at the start of INIT (~0.8 s).
#define INFLATE_DELTA_KPA 0.2f          // INFLATE: default delta, target = zero_for_init + drift + delta,
                                        //          drift = raw - zero_for_init at the moment INFLATE starts.
                                        //          Change at run time with AirControl_SetInflateDelta().
// DEFLATE: the deflate valve stays open as long as the last INFLATE took (inflate_ms),
//          but never longer than DEFLATE_MAX_MS (this limit also applies to ABORT).
#define DEFLATE_MAX_MS 10000U            // Upper limit for one DEFLATE / ABORT deflation.

#define SENSOR_TIMEOUT_MS 1000U         // No reading from a sensor for this long -> fault (-> ABORT -> INIT).

// Pumps: active-high MOSFET outputs, configured by AirSensor_Init().
// Every inflation / deflation (INFLATE, DEFLATE, ABORT and the startup sequence) runs as:
//   pump on, valves closed (PUMP_LEAD_MS) -> valve open -> valve closed, pump still on (PUMP_TRAIL_MS)
//   -> pump off -> next state.
// The inflate pump serves INFLATE and the startup inflation; the deflate pump serves DEFLATE, ABORT
// and the startup deflation.
#define INFLATE_PUMP_GPIO_Port GPIOB    // PUMP1, J9, PB6
#define INFLATE_PUMP_Pin GPIO_PIN_6
#define DEFLATE_PUMP_GPIO_Port GPIOA    // PUMP2, J17, PA15
#define DEFLATE_PUMP_Pin GPIO_PIN_15
#define PUMP_LEAD_MS 2000U              // pump runs this long before the valve opens
#define PUMP_TRAIL_MS 2000U             // pump keeps running this long after the valve closes

#define HX710_ATM_RAW_1 -2731485L        // Set each offset using its own sensor at atmospheric pressure.
#define HX710_ATM_RAW_2 -1222261L
#define HX710_ATM_RAW_3 -735759L

#define HX710_COUNTS_PER_PA_1 710.0f
#define HX710_COUNTS_PER_PA_2 710.0f
#define HX710_COUNTS_PER_PA_3 710.0f

// Startup sequence, run once by AirControl_Init()/AirControl_Update() before the cycle starts.
// 1 = run it; 0 = skip it: every channel starts straight in INIT (valves closed), channel 1's turn first.
#define AIR_STARTUP_ENABLE 1
#define INITIAL_VALVE_INFLATE_DURATION 15000U    // 1. all inflate valves open this long (inflate pump lead / trail around it)
#define INITIAL_USER_WAIT_DURATION 5000U       // 2. all valves closed, pumps off, while the user lies down
#define INITIAL_VALVE_DEFLATE_DURATION  2000U    // 3. all deflate valves open this long (deflate pump lead / trail around it)
#define INITIAL_STABILIZE_DURATION 2000U        // 4. all channels in STABILIZE (valves closed) this long, then INIT
#define INITIAL_MAX_RISE_KPA 1.4f               // a channel stops its startup inflation early once raw is
                                                // this far above its first reading of the startup

// Per-channel cycle: INIT -> INFLATE -> HOLD -> DEFLATE -> STABILIZE -> INIT -> ...
// After the startup sequence:
// - AIR_SNORE_TRIGGER = 1: at most one channel runs a cycle at a time. When a channel leaves INIT
//   the bladder is marked busy; the mark is cleared when that channel enters INIT again (cycle
//   done, normally or via ABORT). The other channels wait in INIT with their valves closed.
// - AIR_SNORE_TRIGGER = 0: the channels take turns, 1 -> 2 -> 3 -> 1 ...: only the channel whose
//   turn it is may leave INIT. The turn passes on when that channel is back in INIT, or right
//   away if it cannot start (sensor fault).
// INFLATE timeout, or sensor fault in INIT/INFLATE/HOLD: -> ABORT -> INIT
// (a sensor fault during DEFLATE or STABILIZE is ignored: both are timed and finish as usual)
typedef enum {
    AIR_INIT,       // valves closed
    AIR_INFLATE,    // inflate pump lead, inflate valve open until target, inflate pump trail
    AIR_HOLD,       // valves closed, pumps off
    AIR_DEFLATE,    // deflate pump lead, deflate valve open for inflate_ms, deflate pump trail
    AIR_ABORT,      // cycle aborted (INFLATE timeout or sensor fault): like DEFLATE, the valve open
                    // long enough to let out what this cycle put in, then INIT
    AIR_STABILIZE   // after DEFLATE: valves closed for STABILIZE_MS so the reading settles, then INIT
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
void AirControl_SetSnoreSide(bool left, bool right); // AIR_SNORE_TRIGGER = 1 only. Call every loop with
                                                     // SnoreMonitor_IsLeftSnoring() / SnoreMonitor_IsRightSnoring().
const AirStatus *AirControl_Status(uint32_t channel);
bool AirControl_StartupDone(void);       // true once the startup sequence has finished
bool AirControl_SetInflateDelta(float kpa); // delta for the next INFLATEs; false if not 0 < kpa < MAX_RISE_KPA
float AirControl_GetInflateDelta(void);


#endif
