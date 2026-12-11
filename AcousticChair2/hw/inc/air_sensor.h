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

/* ------------------------------- snore-driven levels -------------------------------
   Snore flags come from AirControl_SetSnoreSide() (left / right, already confirmed and held).
   Channel map: left only -> channel 0, right only -> channel 2, both sides -> channel 0
   (channel 1 is never used after the startup sequence).

   Level 1:  a channel in INIT for INIT_SETTLE_MS whose side snores -> INFLATE, level = 1.
             The side(s) that started it (L / R / LR) are locked for this channel.
   Level +1: after HOLD_STEP_MS in HOLD, whenever the locked side(s) snore and the level is
             below AIR_MAX_LEVEL -> INFLATE again from the current reading, level + 1.
             (L: left snores, R: right snores, LR: either side snores.)
   Every INFLATE: target = current raw + INFLATE_STEP_KPA, but never above
             the reading at the start of level 1 + TOTAL_MAX_RISE_KPA (at that cap no more
             levels are added).
   Only one channel inflates at a time; if two channels wait, the one that did not
   inflate last goes first. A channel at AIR_MAX_LEVEL, or no longer snoring, stays in HOLD.
   ----------------------------------------------------------------------------------- */
#define AIR_MAX_LEVEL 3U                // highest level of a channel
#define INFLATE_STEP_KPA 0.25f           // pressure added per level (run time: AirControl_SetInflateStep())
#define STEP_MAX_RISE_KPA 0.65f         // safety: one INFLATE stops once raw is this far above its start
#define TOTAL_MAX_RISE_KPA 2.0f         // safety: no target above the reading at the start of level 1 + this
#define HOLD_STEP_MS 10000U             // a channel stays in HOLD at least this long before its next level
#define INFLATE_TIMEOUT_MS 20000U       // safety: one INFLATE never pumps longer than this (-> ABORT)

/* ----------------------------------- deflation -----------------------------------
   Head lifted: the head sensor (channel HEAD_SENSOR_CH, never inflated after the startup)
   reads HEAD_LIFT_DROP_KPA below its highest reading of the last HEAD_LIFT_WINDOW_MS
   -> deflate ALL inflated channels. A channel inflating at that moment closes its valve
   right away. (A rising reading, e.g. lying down, never triggers it.)
   The channels deflate one after another, highest level first (same level: lower number
   first), each for the total time its inflate pump ran (capped at DEFLATE_MAX_MS).
   Each channel on its own: deflate valve open (VALVE_LEAD_MS) -> deflate pump on for its
   time -> pump off, valve still open (VALVE_TRAIL_MS) -> valve closed -> STABILIZE -> INIT,
   level 0; then the next channel. No channel inflates until every channel is back in INIT.
   ABORT (INFLATE timeout or sensor fault in INFLATE / HOLD) deflates that one channel the
   same way (its whole total time), then STABILIZE -> INIT, level 0.
   ----------------------------------------------------------------------------------- */
#define HEAD_SENSOR_CH 1U               // channel whose sensor detects the head lift (log: Sensor2)
#define HEAD_LIFT_DROP_KPA 0.7f         // sudden drop that means "head lifted" (to be measured; see headdrop= in the log)
#define HEAD_LIFT_WINDOW_MS 2000U       // the drop is measured against the highest reading of this long
#define DEFLATE_MAX_MS 120000U           // upper limit of one channel's deflate valve time

#define STABILIZE_MS 5000U              // STABILIZE: valves closed this long after a deflation, before INIT.
#define INIT_SETTLE_MS 5000U            // INIT: how long INIT lasts (from entering it) before INFLATE may start.

#define SENSOR_TIMEOUT_MS 1000U         // No reading from a sensor for this long -> fault.

// Pumps: active-high MOSFET outputs, configured by AirSensor_Init().
// Every inflation / deflation in the cycle (INFLATE, DEFLATE, ABORT) runs as:
//   valve open, pump off (VALVE_LEAD_MS) -> pump on -> pump off, valve still open
//   (VALVE_TRAIL_MS) -> valve closed -> next state.
// The startup sequence starts the pump first instead (STARTUP_PUMP_LEAD_MS, valves closed), so
// the pump's start-up current does not add to three valves already held open:
//   pump on, valves closed (STARTUP_PUMP_LEAD_MS) -> all valves open -> pump off, valves still
//   open (VALVE_TRAIL_MS) -> valves closed.
// The inflate pump serves INFLATE and the startup inflation; the deflate pump serves DEFLATE,
// ABORT and the startup deflation.
#define INFLATE_PUMP_GPIO_Port GPIOB    // PUMP1, J9, PB6
#define INFLATE_PUMP_Pin GPIO_PIN_6
#define DEFLATE_PUMP_GPIO_Port GPIOA    // PUMP2, J17, PA15
#define DEFLATE_PUMP_Pin GPIO_PIN_15
#define VALVE_LEAD_MS 1000U             // valve open this long before the pump starts
#define VALVE_TRAIL_MS 1000U            // valve stays open this long after the pump stopped
#define STARTUP_PUMP_LEAD_MS 1000U      // startup only: pump runs this long before the valves open

#define HX710_ATM_RAW_1 -2731485L        // Set each offset using its own sensor at atmospheric pressure.
#define HX710_ATM_RAW_2 -1222261L
#define HX710_ATM_RAW_3 -735759L

#define HX710_COUNTS_PER_PA_1 710.0f
#define HX710_COUNTS_PER_PA_2 710.0f
#define HX710_COUNTS_PER_PA_3 710.0f

// Startup sequence, run once by AirControl_Init()/AirControl_Update() before the cycle starts.
// 1 = run it; 0 = skip it: every channel starts straight in INIT (valves closed).
#define AIR_STARTUP_ENABLE 1
#define INITIAL_VALVE_INFLATE_DURATION 15000U    // 1. all inflate valves open, inflate pump on, this long (pump lead before, valve trail after)
#define INITIAL_USER_WAIT_DURATION 5000U       // 2. all valves closed, pumps off, while the user lies down
#define INITIAL_VALVE_DEFLATE_DURATION  1000U    // 3. all deflate valves open, deflate pump on, this long (pump lead before, valve trail after)
#define INITIAL_STABILIZE_DURATION 2000U        // 4. all channels in STABILIZE (valves closed) this long, then INIT
#define INITIAL_MAX_RISE_KPA 1.4f               // a channel stops its startup inflation early once raw is
                                                // this far above its first reading of the startup

// Per-channel cycle after the startup sequence:
//   INIT -> INFLATE -> HOLD -> (INFLATE -> HOLD) x up to AIR_MAX_LEVEL
//   head lifted:  -> DEFLATE -> STABILIZE -> INIT
//   INFLATE timeout, or sensor fault in INFLATE / HOLD: -> ABORT -> STABILIZE -> INIT
//   (a sensor fault in INIT restarts INIT; during DEFLATE / ABORT / STABILIZE it is ignored)
typedef enum {
    AIR_INIT,       // valves closed, level 0
    AIR_INFLATE,    // valve lead, inflate pump on until target, valve trail
    AIR_HOLD,       // valves closed, pumps off
    AIR_DEFLATE,    // head lifted: waits for its turn, valve lead, deflate pump on for its total time, valve trail
    AIR_ABORT,      // like DEFLATE, after an INFLATE timeout or a sensor fault
    AIR_STABILIZE   // valves closed for STABILIZE_MS so the reading settles, then INIT
} AirState;

typedef struct {
    int32_t raw_adc;
    float pressure_kpa;
    AirState state;
    uint8_t fault;
    uint8_t level;          // 0 .. AIR_MAX_LEVEL
    uint32_t inflate_total_ms;  // total inflate valve time of all levels; the deflation lasts this long
} AirStatus;

void AirSensor_Init(void);
void AirControl_Init(void);              // non-blocking: starts the startup sequence
void AirControl_Update(void);
void AirControl_SetSnoreSide(bool left, bool right); // call every loop with
                                                     // SnoreMonitor_IsLeftSnoring() / SnoreMonitor_IsRightSnoring()
const AirStatus *AirControl_Status(uint32_t channel);
bool AirControl_StartupDone(void);       // true once the startup sequence has finished
bool AirControl_DeflatingAll(void);      // true from a head lift until every channel is back in INIT
bool AirControl_SetInflateStep(float kpa); // step for the next INFLATEs; false if not 0 < kpa < STEP_MAX_RISE_KPA
float AirControl_GetInflateStep(void);


#endif
