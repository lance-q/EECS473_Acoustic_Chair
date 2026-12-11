#ifndef AIR_SENSOR_H
#define AIR_SENSOR_H
#include "main.h"
#include <stdint.h>
#include <stdbool.h>

// 1 = the mode for calibration, which only prints out the averaged raw ADC values of each channel
// 0 = normal
#define AIR_CALIBRATION_MODE 0

#define AIR_CHANNELS 3U
// Set each offset using its own sensor at atmospheric pressure.
#define HX710_ATM_RAW_1 -2731485L       
#define HX710_ATM_RAW_2 -1222261L
#define HX710_ATM_RAW_3 -735759L

// Conversion coefficients for each channel
#define HX710_COUNTS_PER_PA_1 710.0f
#define HX710_COUNTS_PER_PA_2 710.0f
#define HX710_COUNTS_PER_PA_3 710.0f
// Inflate and deflate pump GPIO Control ports
#define INFLATE_PUMP_GPIO_Port GPIOB    // PUMP1, J9, PB6
#define INFLATE_PUMP_Pin GPIO_PIN_6
#define DEFLATE_PUMP_GPIO_Port GPIOA    // PUMP2, J17, PA15
#define DEFLATE_PUMP_Pin GPIO_PIN_15



// Startup sequence, run once
// Inflate -> Wait -> Deflate -> Init(Normal)
// Open valve: pump first, then valve
// Close valve: valve first, then pump.
#define AIR_STARTUP_ENABLE 1
#define INITIAL_VALVE_INFLATE_DURATION 15000U    
#define INITIAL_USER_WAIT_DURATION 5000U       
#define INITIAL_VALVE_DEFLATE_DURATION  1000U   
#define INITIAL_STABILIZE_DURATION 2000U        
#define INITIAL_MAX_RISE_KPA 1.4f               // a channel stops its startup inflation early once raw is this far above its first reading of the startup



// For normal states, valves always open before the pump starts, and always close after the pump starts. 
#define VALVE_LEAD_MS 1000U             
#define VALVE_TRAIL_MS 1000U            
#define STARTUP_PUMP_LEAD_MS 1000U      // For startup, we changed the order.



// We have multiple levels and will increase a level if snoring is detected on the same side. 
#define AIR_MAX_LEVEL 3U                // highest level of a channel
// Inflation
#define INFLATE_STEP_KPA 0.25f           // pressure added per level
#define STEP_MAX_RISE_KPA 0.65f         // safety: one INFLATE stops once raw is this far above its start
#define TOTAL_MAX_RISE_KPA 2.0f         // safety: no target above the reading at the start of level 1 + this
#define INFLATE_TIMEOUT_MS 20000U       // safety: one INFLATE never pumps longer than this (-> ABORT)
//Hold 
#define HOLD_STEP_MS 10000U             // a channel stays in HOLD at least this long before its next level
// Deflation
#define HEAD_SENSOR_CH 1U               // which channel we use to detect lifting head for deflation. 
#define HEAD_LIFT_DROP_KPA 0.7f         // the sudden drop of pressure to indicate a lift of head.
#define HEAD_LIFT_WINDOW_MS 2000U       // lift head duration
#define DEFLATE_MAX_MS 120000U           // upper limit of one channel's deflate valve time
// Stabilize
#define STABILIZE_MS 5000U              // STABILIZE: valves closed this long after a deflation, before INIT.
#define INIT_SETTLE_MS 5000U            // INIT: how long INIT lasts (from entering it) before INFLATE may start.
// Abort
#define SENSOR_TIMEOUT_MS 1000U         // No reading from a sensor for this long -> fault.

// Per-channel cycle after the startup sequence:
//   INIT -> INFLATE -> HOLD -> (INFLATE -> HOLD) x up to AIR_MAX_LEVEL
//   head lifted:  -> DEFLATE -> STABILIZE -> INIT
//   INFLATE timeout, or sensor fault in INFLATE / HOLD: -> ABORT -> STABILIZE -> INIT
//   (a sensor fault in INIT restarts INIT; during DEFLATE / ABORT / STABILIZE it is ignored)
typedef enum {
    AIR_INIT,       
    AIR_INFLATE,    
    AIR_HOLD,       
    AIR_DEFLATE,    
    AIR_ABORT,      // like DEFLATE, after an INFLATE timeout or a sensor fault
    AIR_STABILIZE   // valves closed for STABILIZE_MS so the reading settles, then INIT
} AirState;

typedef struct {
    int32_t raw_adc;
    float pressure_kpa;
    AirState state;
    uint8_t fault;
    uint8_t level;          
    uint32_t inflate_total_ms;  // total inflate valve time of all levels; the deflation lasts this long
} AirStatus; // status for each channel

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

// returns the raw values using clock and data line (clocking 25 bits)
// raw -> pressure: (raw - HX710_ATM_RAW_x) / HX710_COUNTS_PER_PA_x  [Pa]
bool AirSensor_ReadRaw(uint32_t ch, int32_t *raw);

// Solenoid valves: one inflate and one deflate valve per channel (GPIO, active high).
void AirValve_OpenInflate(uint32_t ch);    // inflate valve open, deflate valve closed
void AirValve_OpenDeflate(uint32_t ch);    // deflate valve open, inflate valve closed
void AirValve_CloseBoth(uint32_t ch);      // both valves of the channel closed

// Pumps: MOSFET outputs, active high 
void AirPump_SetInflate(bool on);
void AirPump_SetDeflate(bool on);

#endif