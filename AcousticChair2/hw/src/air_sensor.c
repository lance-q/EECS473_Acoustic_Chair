#include "air_sensor.h"
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include "usbd_cdc_if.h"

// air_sensor.h defines AirState and AirStatus

typedef struct {
    GPIO_TypeDef *dp, *cp, *ip, *ep;    // port: data, clock, inflate, deflate
    uint16_t d, c, in, ex;              // pin: data, clock, inflate, deflate
    int32_t offset;
    float scale;
} Pins;

// pins[0]: sensor1 (HX710_CLK + HX710_DATA) <-> VAVLE_CTRL + DEFLATE_VALVE_CTRL
// pins[1]: sensor2 (HX710_CLK_2 + HX710_DATA_2) <-> VAVLE_2_CTRL + DEFLATE_VALVE_2_CTRL
// pins[2]: sensor3 (HX710_CLK_3 + HX710_DATA_3) <-> VAVLE_3_CTRL + DEFLATE_VALVE_3_CTRL
static const Pins pins[AIR_CHANNELS] = {
    {HX710_DATA_GPIO_Port,HX710_CLK_GPIO_Port,VALVE_CTRL_GPIO_Port,DEFLATE_VALVE_CTRL_GPIO_Port,
     HX710_DATA_Pin,HX710_CLK_Pin,VALVE_CTRL_Pin,DEFLATE_VALVE_CTRL_Pin,HX710_ATM_RAW_1,HX710_COUNTS_PER_PA_1},
    {HX710_DATA_2_GPIO_Port,HX710_CLK_2_GPIO_Port,VALVE_2_CTRL_GPIO_Port,DEFLATE_VALVE_2_CTRL_GPIO_Port,
     HX710_DATA_2_Pin,HX710_CLK_2_Pin,VALVE_2_CTRL_Pin,DEFLATE_VALVE_2_CTRL_Pin,HX710_ATM_RAW_2,HX710_COUNTS_PER_PA_2},
    {HX710_DATA_3_GPIO_Port,HX710_CLK_3_GPIO_Port,VALVE_3_CTRL_GPIO_Port,DEFLATE_VALVE_3_CTRL_GPIO_Port,
     HX710_DATA_3_Pin,HX710_CLK_3_Pin,VALVE_3_CTRL_Pin,DEFLATE_VALVE_3_CTRL_Pin,HX710_ATM_RAW_3,HX710_COUNTS_PER_PA_3}
};

#if AIR_CHANNELS < 3
#error "The snore channel map uses channels 0 and 2."
#endif
#if HEAD_SENSOR_CH >= AIR_CHANNELS || HEAD_SENSOR_CH == 0 || HEAD_SENSOR_CH == 2
#error "HEAD_SENSOR_CH must be a channel that is never inflated (not 0 or 2)."
#endif
#if HEAD_LIFT_WINDOW_MS > 3000U
#error "HEAD_LIFT_WINDOW_MS is limited by HEAD_HIST_LEN (about 3 s of readings)."
#endif

/* Phases inside a state (the pump only runs in PH_VALVE, always into an open valve):
   INFLATE:         PH_LEAD  inflate valve open, pump off, for VALVE_LEAD_MS
                    PH_VALVE valve open, inflate pump on until the target
                    PH_TRAIL pump off, valve still open, for VALVE_TRAIL_MS, then HOLD
   DEFLATE / ABORT: PH_WAIT  valve closed, waiting for its turn
                    PH_LEAD  deflate valve open, pump off, for VALVE_LEAD_MS
                    PH_VALVE valve open, deflate pump on for deflate_ms
                    PH_TRAIL pump off, valve still open, for VALVE_TRAIL_MS, then STABILIZE
   PH_NONE:         every other state */
typedef enum { PH_NONE, PH_LEAD, PH_VALVE, PH_TRAIL, PH_WAIT } Phase;

// Side(s) that started a channel's levels; decides which snoring adds a level.
typedef enum { TRIG_LEFT, TRIG_RIGHT, TRIG_BOTH } SnoreTrigger;

typedef struct {
    AirStatus status;       // raw, kPa, state, fault, level, inflate_total_ms
    uint32_t since;         // time (HAL_GetTick) when the current state was entered
    Phase phase;            // phase inside INFLATE / DEFLATE / ABORT
    uint32_t phase_since;   // time the current phase began
    uint32_t last_read;     // last time it successfully read HX710

    // Startup: first raw reading, reference for the startup over-inflation limit.
    int32_t startup_ref_raw;
    bool startup_ref_ok;

    // INIT: a reading has arrived since the channel entered INIT (level 1 starts from it).
    bool init_read;

    // Levels: set when level 1 starts, valid while level > 0.
    SnoreTrigger trigger;   // side(s) that started level 1
    int32_t cap_raw;        // reading at the start of level 1 + TOTAL_MAX_RISE_KPA: no target above this

    // INFLATE: set at the moment INFLATE starts.
    int32_t start_raw;      // raw at that moment; STEP_MAX_RISE_KPA is measured from it
    int32_t target_raw;     // INFLATE stops once raw reaches this

    // DEFLATE / ABORT / STABILIZE
    uint32_t deflate_ms;    // deflate valve time of the current DEFLATE / ABORT
    uint32_t stabilize_ms;  // how long the current STABILIZE lasts
    const char *abort_why;  // "ABORT_TIMEOUT" or "ABORT_SENSOR", shown in the log
} Channel;

static Channel channels[AIR_CHANNELS];

static float inflate_step_kpa = INFLATE_STEP_KPA;   // pressure added per level, adjustable

static bool snore_left = false;     // latest snore flags, set by AirControl_SetSnoreSide()
static bool snore_right = false;
static bool deflate_all = false;    // head lifted: deflating every inflated channel, no INFLATE
static int32_t last_inflated = -1;  // channel that inflated last (queue order), -1 = none yet

// Head sensor (channel HEAD_SENSOR_CH): its readings of the last seconds, for the head-lift check.
#define HEAD_HIST_LEN 32U               // ~3 s at 10 readings per second
static int32_t head_hist_raw[HEAD_HIST_LEN];
static uint32_t head_hist_t[HEAD_HIST_LEN];
static uint32_t head_hist_n;            // valid entries
static uint32_t head_hist_next;         // where the next entry goes
static int32_t head_drop_max;           // largest drop seen since the last log line (raw counts)


#if AIR_CALIBRATION_MODE
// Sum and count of the valid raw samples since the last CAL log line, per channel.
static int64_t cal_sum[AIR_CHANNELS];
static uint32_t cal_n[AIR_CHANNELS];
#endif

static void delay_us(uint32_t us) { // delay in us
    uint32_t start = DWT->CYCCNT; // counts how many clock cycles the cpu has elapsed
    while ((uint32_t)(DWT->CYCCNT-start) < us * (SystemCoreClock/1000000U)) {}
}

static int32_t kpa_to_raw(uint32_t i, float kpa) { // a pressure difference in kPa -> raw counts
    return (int32_t)(kpa * pins[i].scale * 1000.0f);
}

static uint32_t deflate_limit(uint32_t ms) { // a deflate time, capped at DEFLATE_MAX_MS
    return ms < DEFLATE_MAX_MS ? ms : DEFLATE_MAX_MS;
}

void AirValve_CloseBoth(uint32_t i) { // close both valves of one channel (valve ctrl gpio low)
    HAL_GPIO_WritePin(pins[i].ip, pins[i].in, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(pins[i].ep, pins[i].ex, GPIO_PIN_RESET);
}

void AirValve_OpenInflate(uint32_t i) { // only the inflate valve open
    AirValve_CloseBoth(i);
    HAL_GPIO_WritePin(pins[i].ip, pins[i].in, GPIO_PIN_SET);
}

void AirValve_OpenDeflate(uint32_t i) { // only the deflate valve open
    AirValve_CloseBoth(i);
    HAL_GPIO_WritePin(pins[i].ep, pins[i].ex, GPIO_PIN_SET);
}

/*************************** per-channel state cycle **************************/
/*   INIT -> INFLATE -> HOLD (-> INFLATE -> HOLD ...) -> DEFLATE -> STABILIZE -> INIT   */

static void set_phase(uint32_t i, Phase phase, uint32_t now) {
    channels[i].phase = phase;
    channels[i].phase_since = now;
}

static void set_init(uint32_t i, uint32_t now) { // AIR_INIT: valves closed, level 0
    Channel *s = &channels[i];
    AirValve_CloseBoth(i);
    s->status.state = AIR_INIT;
    s->since = now;
    set_phase(i, PH_NONE, now);
    s->init_read = false;       // wait for a fresh reading before level 1 may start
    s->status.level = 0;
    s->status.inflate_total_ms = 0;
    s->abort_why = 0;
}

static void set_inflate(uint32_t i, uint32_t now) { // AIR_INFLATE: valve open first, pump after VALVE_LEAD_MS
    AirValve_OpenInflate(i);
    channels[i].status.state = AIR_INFLATE;
    channels[i].since = now;
    set_phase(i, PH_LEAD, now);
}

static void set_hold(uint32_t i, uint32_t now) { // AIR_HOLD: valves closed, pump off
    AirValve_CloseBoth(i);
    channels[i].status.state = AIR_HOLD;
    channels[i].since = now;
    set_phase(i, PH_NONE, now);
}

static void set_stabilize(uint32_t i, uint32_t now, uint32_t ms) { // AIR_STABILIZE for ms, valves closed
    AirValve_CloseBoth(i);
    channels[i].status.state = AIR_STABILIZE;
    channels[i].since = now;
    channels[i].stabilize_ms = ms;
    set_phase(i, PH_NONE, now);
}

/* Leave INFLATE / HOLD to let out everything this channel has put in: AIR_DEFLATE (head
   lifted) or AIR_ABORT. A running inflation stops at once (valve closed, inflate pump off)
   and its pump time so far is counted. The channel then waits (PH_WAIT) for its turn,
   see deflate_update(). */
static void start_deflate(uint32_t i, uint32_t now, AirState state, const char *why) {
    Channel *s = &channels[i];
    if (s->status.state == AIR_INFLATE && s->phase == PH_VALVE) {
        s->status.inflate_total_ms += now - s->phase_since;
    }
    AirValve_CloseBoth(i);
    s->status.state = state;
    s->since = now;
    s->abort_why = why;
    s->deflate_ms = deflate_limit(s->status.inflate_total_ms);
    if (s->deflate_ms == 0U) {
        set_stabilize(i, now, STABILIZE_MS);    // nothing went in: nothing to let out
    } else {
        set_phase(i, PH_WAIT, now);
    }
}

/* Sensor fault (only called after the startup sequence). */
static void abort_on_fault(uint32_t i, uint32_t now) {
    switch (channels[i].status.state) {
    case AIR_INIT:      // no level yet: INIT starts again (waits for a fresh reading once the sensor is back)
        set_init(i, now);
        break;
    case AIR_INFLATE:   // let out everything this channel has put in
    case AIR_HOLD:
        start_deflate(i, now, AIR_ABORT, "ABORT_SENSOR");
        break;
    case AIR_DEFLATE:   // ignored: DEFLATE / ABORT / STABILIZE are timed and finish as usual
    case AIR_ABORT:     // (the fault stays flagged; INIT then waits for the sensor to recover)
    case AIR_STABILIZE:
        break;
    }
}

/* Head lifted: every inflated channel deflates (one after another, see deflate_update()). */
static void start_deflate_all(uint32_t now) {
    deflate_all = true;
    for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
        AirState st = channels[i].status.state;
        if (channels[i].status.level > 0U && (st == AIR_INFLATE || st == AIR_HOLD)) {
            start_deflate(i, now, AIR_DEFLATE, 0);
        }
    }
}

static void head_hist_clear(void) {
    head_hist_n = 0;
    head_hist_next = 0;
}

/* One new reading of the head sensor (after the startup sequence). Head lifted: the reading
   is HEAD_LIFT_DROP_KPA below the highest reading of the last HEAD_LIFT_WINDOW_MS
   -> every inflated channel deflates (only if one is inflated and no deflation is running). */
static void head_lift_check(int32_t raw, uint32_t now) {
    int32_t peak = raw;
    for (uint32_t k = 0; k < head_hist_n; k++) {
        if ((uint32_t)(now - head_hist_t[k]) > HEAD_LIFT_WINDOW_MS) continue;  // too old
        if (head_hist_raw[k] > peak) peak = head_hist_raw[k];
    }
    int32_t drop = peak - raw;
    if (drop > head_drop_max) head_drop_max = drop;

    head_hist_raw[head_hist_next] = raw;
    head_hist_t[head_hist_next] = now;
    head_hist_next = (head_hist_next + 1U) % HEAD_HIST_LEN;
    if (head_hist_n < HEAD_HIST_LEN) head_hist_n++;

    if (drop < kpa_to_raw(HEAD_SENSOR_CH, HEAD_LIFT_DROP_KPA) || deflate_all) return;

    bool inflated = false;
    for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
        AirState st = channels[i].status.state;
        if (channels[i].status.level > 0U && (st == AIR_INFLATE || st == AIR_HOLD)) inflated = true;
    }
    if (!inflated) return;          // nothing to let out

    start_deflate_all(now);
    head_hist_clear();              // a new window starts after the lift
}

/********************************** startup ***********************************/
/* Runs once before the per-channel cycle starts, without blocking. Unlike the cycle, the
   pump starts first here (valves closed), so its start-up current does not add to three
   valves already held open:
     1. inflate pump on            for STARTUP_PUMP_LEAD_MS (valves closed)
        all inflate valves open    for INITIAL_VALVE_INFLATE_DURATION, pump on (or until every
                                   channel reached INITIAL_MAX_RISE_KPA and closed its valve early)
        pump off, valves open      for VALVE_TRAIL_MS, then valves closed
     2. everything off             for INITIAL_USER_WAIT_DURATION (user lies down)
     3. deflate pump on            for STARTUP_PUMP_LEAD_MS (valves closed)
        all deflate valves open    for INITIAL_VALVE_DEFLATE_DURATION, pump on
        pump off, valves open      for VALVE_TRAIL_MS
     4. every channel in STABILIZE for INITIAL_STABILIZE_DURATION (valves closed)
   then every channel starts its cycle in AIR_INIT.
   Each step only records its start time; startup_update() is called from
   AirControl_Update() and moves on once the time has passed. */

typedef enum {
    STARTUP_INFLATE_LEAD,   // inflate pump on, valves closed
    STARTUP_INFLATE,        // inflate valves open, inflate pump on
    STARTUP_INFLATE_TRAIL,  // pump off, inflate valves still open
    STARTUP_WAIT_USER,      // everything off
    STARTUP_DEFLATE_LEAD,   // deflate pump on, valves closed
    STARTUP_DEFLATE,        // deflate valves open, deflate pump on
    STARTUP_DEFLATE_TRAIL,  // pump off, deflate valves still open
    STARTUP_DONE
} StartupStep;

static StartupStep startup_step = STARTUP_DONE;
static uint32_t startup_since;      // time the current startup step began

static void startup_update(uint32_t now) {
    uint32_t elapsed = now - startup_since;

    switch (startup_step) {
    case STARTUP_INFLATE_LEAD:      // inflate pump started by AirControl_Init()
        if (elapsed < STARTUP_PUMP_LEAD_MS) return;
        for (uint32_t i = 0; i < AIR_CHANNELS; i++) AirValve_OpenInflate(i);
        startup_step = STARTUP_INFLATE;     // pump running: valves open
        break;

    case STARTUP_INFLATE: {
        bool any_open = false;      // a channel closes early once it reaches INITIAL_MAX_RISE_KPA
        for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
            if (pins[i].ip->ODR & pins[i].in) any_open = true;
        }
        if (elapsed < INITIAL_VALVE_INFLATE_DURATION && any_open) return;
        startup_step = STARTUP_INFLATE_TRAIL;   // inflate pump off, valves still open
        break;
    }

    case STARTUP_INFLATE_TRAIL:
        if (elapsed < VALVE_TRAIL_MS) return;
        for (uint32_t i = 0; i < AIR_CHANNELS; i++) AirValve_CloseBoth(i);
        startup_step = STARTUP_WAIT_USER;
        break;

    case STARTUP_WAIT_USER:
        if (elapsed < INITIAL_USER_WAIT_DURATION) return;
        startup_step = STARTUP_DEFLATE_LEAD;    // deflate pump on, valves closed
        break;

    case STARTUP_DEFLATE_LEAD:
        if (elapsed < STARTUP_PUMP_LEAD_MS) return;
        for (uint32_t i = 0; i < AIR_CHANNELS; i++) AirValve_OpenDeflate(i);
        startup_step = STARTUP_DEFLATE;     // pump running: valves open
        break;

    case STARTUP_DEFLATE:
        if (elapsed < INITIAL_VALVE_DEFLATE_DURATION) return;
        startup_step = STARTUP_DEFLATE_TRAIL;   // deflate pump off, valves still open
        break;

    case STARTUP_DEFLATE_TRAIL:
        if (elapsed < VALVE_TRAIL_MS) return;
        for (uint32_t i = 0; i < AIR_CHANNELS; i++) set_stabilize(i, now, INITIAL_STABILIZE_DURATION);
        startup_step = STARTUP_DONE;        // valves closed
        break;

    default:
        return;
    }
    startup_since = now;
}

/* Pump outputs: startup pump lead + valves open (STARTUP_*_LEAD, STARTUP_INFLATE / _DEFLATE),
   or a channel in PH_VALVE (its valve is open). */
void AirPump_SetInflate(bool on) { // inflate pump MOSFET (PB6), active high
    HAL_GPIO_WritePin(INFLATE_PUMP_GPIO_Port, INFLATE_PUMP_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void AirPump_SetDeflate(bool on) { // deflate pump MOSFET (PA15), active high
    HAL_GPIO_WritePin(DEFLATE_PUMP_GPIO_Port, DEFLATE_PUMP_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void update_pumps(void) {
    bool in = startup_step == STARTUP_INFLATE_LEAD || startup_step == STARTUP_INFLATE;
    bool out = startup_step == STARTUP_DEFLATE_LEAD || startup_step == STARTUP_DEFLATE;

    for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
        if (channels[i].phase != PH_VALVE) continue;
        AirState st = channels[i].status.state;
        if (st == AIR_INFLATE) in = true;
        else if (st == AIR_DEFLATE || st == AIR_ABORT) out = true;
    }

    AirPump_SetInflate(in);
    AirPump_SetDeflate(out);
}

/************************** inflation: levels and queue *************************/

/* Level 1: the snore flags pick channel 0 for left (alone or with right) and
   channel 2 for right alone. */
static bool snore_picks(uint32_t i, SnoreTrigger *trig) {
    if (i == 0U && snore_left) {
        *trig = snore_right ? TRIG_BOTH : TRIG_LEFT;
        return true;
    }
    if (i == 2U && snore_right && !snore_left) {
        *trig = TRIG_RIGHT;
        return true;
    }
    return false;
}

/* Next level: the side(s) that started the channel still snore (LR: either side). */
static bool trigger_snoring(SnoreTrigger trig) {
    switch (trig) {
    case TRIG_LEFT:  return snore_left;
    case TRIG_RIGHT: return snore_right;
    case TRIG_BOTH:  return snore_left || snore_right;
    }
    return false;
}

/* Whether channel i wants to INFLATE now: level 1 from INIT, or the next level from HOLD. */
static bool wants_inflate(uint32_t i, uint32_t now, SnoreTrigger *trig) {
    const Channel *s = &channels[i];
    if (s->status.fault) return false;

    switch (s->status.state) {
    case AIR_INIT:
        if (!s->init_read || (uint32_t)(now - s->since) < INIT_SETTLE_MS) return false;
        return snore_picks(i, trig);
    case AIR_HOLD:
        if (s->status.level >= AIR_MAX_LEVEL) return false;
        if ((uint32_t)(now - s->since) < HOLD_STEP_MS) return false;
        if (s->status.raw_adc >= s->cap_raw) return false;     // already at the total cap
        *trig = s->trigger;
        return trigger_snoring(s->trigger);
    default:
        return false;
    }
}

static void start_inflate(uint32_t i, uint32_t now, SnoreTrigger trig) {
    Channel *s = &channels[i];
    if (s->status.state == AIR_INIT) {      // level 1: lock the side(s), set the total cap
        s->status.level = 0;
        s->status.inflate_total_ms = 0;
        s->trigger = trig;
        s->cap_raw = s->status.raw_adc + kpa_to_raw(i, TOTAL_MAX_RISE_KPA);  // from the level-1 start reading
    }
    s->status.level++;
    s->start_raw = s->status.raw_adc;       // the current reading is this level's zero
    int32_t target = s->start_raw + kpa_to_raw(i, inflate_step_kpa);
    s->target_raw = target < s->cap_raw ? target : s->cap_raw;
    set_inflate(i, now);
    last_inflated = (int32_t)i;
}

/* Only one channel inflates at a time. Of two waiting channels, the one that did not
   inflate last goes first. Nothing inflates while every channel deflates (head lifted). */
static void inflate_schedule(uint32_t now) {
    if (deflate_all) return;
    for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
        if (channels[i].status.state == AIR_INFLATE) return;
    }

    int32_t pick = -1;
    SnoreTrigger pick_trig = TRIG_LEFT;
    for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
        SnoreTrigger trig;
        if (!wants_inflate(i, now, &trig)) continue;
        if (pick < 0 || pick == last_inflated) {    // prefer a channel that did not inflate last
            pick = (int32_t)i;
            pick_trig = trig;
        }
    }
    if (pick >= 0) start_inflate((uint32_t)pick, now, pick_trig);
}

/******************************* deflation queue *******************************/

/* DEFLATE / ABORT channels, one at a time, highest level first (same level: lower channel
   first). Each one: deflate valve open (VALVE_LEAD_MS) -> deflate pump on for deflate_ms ->
   pump off, valve still open (VALVE_TRAIL_MS) -> valve closed -> STABILIZE. Then the next. */
static void deflate_update(uint32_t now) {
    int32_t active = -1;    // channel in its valve lead / pump / valve trail
    int32_t next = -1;      // waiting channel that goes next

    for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
        Channel *s = &channels[i];
        if (s->status.state != AIR_DEFLATE && s->status.state != AIR_ABORT) continue;
        uint32_t in_phase = now - s->phase_since;

        switch (s->phase) {
        case PH_LEAD:       // valve open, pump off
            if (in_phase >= VALVE_LEAD_MS) set_phase(i, PH_VALVE, now);    // deflate pump on
            active = (int32_t)i;
            break;
        case PH_VALVE:      // valve open, pump on
            if (in_phase >= s->deflate_ms) set_phase(i, PH_TRAIL, now);    // pump off, valve still open
            active = (int32_t)i;
            break;
        case PH_TRAIL:      // pump off, valve open
            if (in_phase >= VALVE_TRAIL_MS) {
                set_stabilize(i, now, STABILIZE_MS);    // valve closed, let the reading settle
            } else {
                active = (int32_t)i;
            }
            break;
        case PH_WAIT:
            if (next < 0 || s->status.level > channels[next].status.level) next = (int32_t)i;
            break;
        default:
            break;
        }
    }

    if (active < 0 && next >= 0) {
        AirValve_OpenDeflate((uint32_t)next);           // its turn: valve first, pump after VALVE_LEAD_MS
        set_phase((uint32_t)next, PH_LEAD, now);
    }
}

/********************************* HX710 reading ********************************/

// return true if the 24-bit data in ith HX710 is ready and read that data
bool AirSensor_ReadRaw(uint32_t i, int32_t *raw) {
    const Pins *p = &pins[i];
    if (HAL_GPIO_ReadPin(p->dp, p->d) != GPIO_PIN_RESET) return false; // data is not ready if it is HIGH

    uint32_t v = 0;
    uint32_t mask = __get_PRIMASK();    // save current interrupt state
    __disable_irq();                    // disable interrupt

    for(uint32_t b = 0; b < 24; b++) { // will read in one bit for each rising edge (LOW -> HIGH)
        HAL_GPIO_WritePin(p->cp, p->c, GPIO_PIN_SET);
        delay_us(1);
        v = (v << 1) | (HAL_GPIO_ReadPin(p->dp, p->d) == GPIO_PIN_SET);
        HAL_GPIO_WritePin(p->cp, p->c, GPIO_PIN_RESET);
        delay_us(1);
    }

    // 25th pulse: next conversion is the differential input (pressure), 10 Hz
    HAL_GPIO_WritePin(p->cp, p->c, GPIO_PIN_SET);
    delay_us(1);
    HAL_GPIO_WritePin(p->cp, p->c, GPIO_PIN_RESET);
    delay_us(1);

    __set_PRIMASK(mask);            // enable interrupt

    if(v & 0x800000U) { // convert 24-bit to 32-bit, check the sign bit (bit 23)
        v |= 0xFF000000U;
    }

    *raw=(int32_t)v;
    return true;
}
// Raw to kpa
static float convert(uint32_t i, int32_t raw){
    float converted = (raw - pins[i].offset) / (pins[i].scale * 1000.0f);
    channels[i].status.pressure_kpa=converted;
    return converted;
}

/* One new reading (s->status.raw_adc) for channel i.
   Only called after startup and while the sensor is healthy. */
static void channel_step(uint32_t i, uint32_t now) {
    Channel *s = &channels[i];
    int32_t raw = s->status.raw_adc;

    switch (s->status.state) {
    case AIR_INIT:
        /* A fresh reading in this INIT: level 1 may start from it (see inflate_schedule()). */
        s->init_read = true;
        break;

    case AIR_INFLATE: {
        if (s->phase != PH_VALVE) break;    // valve lead / trail are timed, see AirControl_Update()
        bool reached = raw >= s->target_raw;                                    // this level's target
        bool too_high = raw - s->start_raw > kpa_to_raw(i, STEP_MAX_RISE_KPA);  // safety: rise during this INFLATE
        if (reached || too_high) {
            s->status.inflate_total_ms += now - s->phase_since;     // inflate pump time of this level
            set_phase(i, PH_TRAIL, now);    // pump off, valve stays open VALVE_TRAIL_MS, then HOLD
        }
        break;
    }
    case AIR_HOLD:      // next level: inflate_schedule(); head lift: head_lift_check()
    case AIR_DEFLATE:   // deflate_update()
    case AIR_ABORT:     // deflate_update()
    case AIR_STABILIZE: // ends after stabilize_ms, see AirControl_Update()
        break;
    }
}

/**************************** air_sensor interface ****************************/

void AirSensor_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; // enable trace so that we can use DWT
    DWT->CYCCNT = 0;                                // counter initialized to 0
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;            // enable cycle counter (increment 1 for each CPU clock cycle)

    for(uint32_t i = 0; i < AIR_CHANNELS; i++) {
        AirValve_CloseBoth(i);
        HAL_GPIO_WritePin(pins[i].cp, pins[i].c, GPIO_PIN_RESET);
    }

    // Pump MOSFET outputs: push-pull, off (also set up by CubeMX; kept so the pumps never depend on it).
    HAL_GPIO_WritePin(INFLATE_PUMP_GPIO_Port, INFLATE_PUMP_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DEFLATE_PUMP_GPIO_Port, DEFLATE_PUMP_Pin, GPIO_PIN_RESET);
    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Pin = INFLATE_PUMP_Pin;
    HAL_GPIO_Init(INFLATE_PUMP_GPIO_Port, &gpio);
    gpio.Pin = DEFLATE_PUMP_Pin;
    HAL_GPIO_Init(DEFLATE_PUMP_GPIO_Port, &gpio);
}

void AirControl_Init(void) { // non-blocking: starts the startup sequence and returns
    memset(channels, 0, sizeof(channels));
    uint32_t now = HAL_GetTick();

    snore_left = false;
    snore_right = false;
    deflate_all = false;
    last_inflated = -1;
    head_hist_clear();
    head_drop_max = 0;

    for(uint32_t i = 0; i < AIR_CHANNELS; i++) {
        channels[i].last_read = now;
        set_init(i, now);
    }

#if AIR_CALIBRATION_MODE || !AIR_STARTUP_ENABLE
    startup_step = STARTUP_DONE;    // calibration (never open a valve) or startup sequence disabled
#else
    startup_step = STARTUP_INFLATE_LEAD;    // inflate pump first, valves after STARTUP_PUMP_LEAD_MS
#endif
    startup_since = now;
    update_pumps();
}

bool AirControl_StartupDone(void) { // true once the startup sequence has finished
    return startup_step == STARTUP_DONE;
}

bool AirControl_DeflatingAll(void) { // true from a head lift until every channel is back in INIT
    return deflate_all;
}

bool AirControl_SetInflateStep(float kpa) { // used from the next INFLATE on
    if (!(kpa > 0.0f && kpa < STEP_MAX_RISE_KPA)) return false;
    inflate_step_kpa = kpa;
    return true;
}

float AirControl_GetInflateStep(void) {
    return inflate_step_kpa;
}

void AirControl_SetSnoreSide(bool left, bool right) { // latest snore flag of each side (confirmed, held)
    snore_left = left;
    snore_right = right;
}

const AirStatus *AirControl_Status(uint32_t i) { // get current channel status
    return i < AIR_CHANNELS ? &channels[i].status : 0;
}

void AirControl_Update(void) {
    uint32_t now = HAL_GetTick();

    if (startup_step != STARTUP_DONE) startup_update(now);

    /* Time-based steps before reading any converter. */
    for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
        Channel *s = &channels[i];
        if (startup_step == STARTUP_DONE) {
            uint32_t in_phase = now - s->phase_since;
            if (s->status.state == AIR_INFLATE) {
                if (s->phase == PH_LEAD && in_phase >= VALVE_LEAD_MS) {
                    set_phase(i, PH_VALVE, now);    // valve is open: inflate pump on
                } else if (s->phase == PH_VALVE && in_phase >= INFLATE_TIMEOUT_MS) {
                    start_deflate(i, now, AIR_ABORT, "ABORT_TIMEOUT");  // safety: let out all of this channel
                } else if (s->phase == PH_TRAIL && in_phase >= VALVE_TRAIL_MS) {
                    set_hold(i, now);               // valve closed (pump already off)
                }
            } else if (s->status.state == AIR_STABILIZE &&
                       (uint32_t)(now - s->since) >= s->stabilize_ms) {
                set_init(i, now);                   // settled: back to INIT (level 0)
            }
        }
        if (!s->status.fault && (uint32_t)(now - s->last_read) >= SENSOR_TIMEOUT_MS) {
            s->status.fault = 1;    // no reading for too long
            if (startup_step == STARTUP_DONE) abort_on_fault(i, now);
        }
    }

    for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
        Channel *s = &channels[i];
        int32_t raw;
        if (!AirSensor_ReadRaw(i, &raw)) continue;

        now = HAL_GetTick();
        s->last_read = now;

        /* Reject obvious stuck-low and saturated converter words. */
        if (raw == 0 || raw == -1 || raw == 8388607 || raw == -8388608) {
            if (!s->status.fault) {
                s->status.fault = 1;
                if (startup_step == STARTUP_DONE) abort_on_fault(i, now);
            }
            continue;
        }

        s->status.raw_adc = raw;
        convert(i, raw);        // kPa (absolute, via HX710_ATM_RAW_x) is only used for the log
#if AIR_CALIBRATION_MODE
        cal_sum[i] += raw;
        cal_n[i]++;
#endif
        if (s->status.fault) {  // sensor is back
            s->status.fault = 0;
            // DEFLATE, ABORT and STABILIZE finish first (they then go on to INIT);
            // a channel in INIT starts INIT again.
            if (startup_step == STARTUP_DONE && s->status.state == AIR_INIT) set_init(i, now);
            continue;
        }

        if (startup_step != STARTUP_DONE) {
            /* Startup is timed; only guard against over-inflation, relative to
               this channel's first reading of the startup. */
            if (!s->startup_ref_ok) {
                s->startup_ref_raw = raw;
                s->startup_ref_ok = true;
            } else if (startup_step == STARTUP_INFLATE &&
                       raw - s->startup_ref_raw > kpa_to_raw(i, INITIAL_MAX_RISE_KPA)) {
                AirValve_CloseBoth(i);
            }
            continue;
        }

#if AIR_CALIBRATION_MODE
        (void)channel_step;     // controller disabled: valves never open
        (void)head_lift_check;
#else
        if (i == HEAD_SENSOR_CH) head_lift_check(raw, now);    // head lifted -> deflate all
        channel_step(i, now);
#endif
    }

#if AIR_CALIBRATION_MODE
    (void)deflate_update;       // controller disabled
    (void)inflate_schedule;
#else
    if (startup_step == STARTUP_DONE) {
        now = HAL_GetTick();
        deflate_update(now);

        if (deflate_all) {      // head-lift deflation is over once every channel is back in INIT
            bool all_init = true;
            for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
                if (channels[i].status.state != AIR_INIT) all_init = false;
            }
            if (all_init) deflate_all = false;
        }

        inflate_schedule(now);
    }
#endif

    update_pumps();

    /* Log all channels on one line once per second over USB CDC. */
    static uint32_t last_log = 0;
    if ((uint32_t)(HAL_GetTick() - last_log) >= 1000U) {
        static char msg[400];
        unsigned used = 0;
#if AIR_CALIBRATION_MODE
        /* CSV: CAL,t_ms,raw1,n1,raw2,n2,raw3,n3
           rawX is the mean of the nX valid pressure samples since the previous line
           (about 10 per second); nX = 0 means that sensor gave no valid data. */
        int n = snprintf(msg, sizeof(msg), "CAL,%lu", (unsigned long)HAL_GetTick());
        if (n < 0 || (unsigned)n >= sizeof(msg)) return;
        used = (unsigned)n;
        for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
            long avg = cal_n[i] ? (long)(cal_sum[i] / (int64_t)cal_n[i]) : 0L;
            n = snprintf(msg + used, sizeof(msg) - used, ",%ld,%lu",
                avg, (unsigned long)cal_n[i]);
            if (n < 0 || (unsigned)n >= sizeof(msg) - used) return;
            used += (unsigned)n;
        }
#else
        /* Cycle state of each channel; during the startup sequence every channel
           shows the startup step instead (the cycle has not started yet).
           lv = level (with the locked side), in = total inflate valve time. */
        static const char *const state_names[] = {"INIT", "INFLATE", "HOLD", "DEFLATE", "ABORT", "STABILIZE"};
        static const char *const startup_names[] = {"START_INFLATE(lead)", "START_INFLATE", "START_INFLATE(trail)",
                                                    "START_WAIT",
                                                    "START_DEFLATE(lead)", "START_DEFLATE", "START_DEFLATE(trail)",
                                                    "DONE"};
        static const char *const phase_names[] = {"", "(lead)", "", "(trail)", "(wait)"};
        static const char *const trig_names[] = {"(L)", "(R)", "(LR)"};

        for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
            const Channel *c = &channels[i];
            const AirStatus *p = &c->status;
            int32_t milli = (int32_t)(p->pressure_kpa * 1000.0f);
            uint32_t mag = (uint32_t)(milli < 0 ? -milli : milli);

            /* Report commanded GPIO output levels, not the phase variable. */
            bool in = (pins[i].ip->ODR & pins[i].in) != 0;
            bool ex = (pins[i].ep->ODR & pins[i].ex) != 0;
            const char *valve = p->fault ? "FAULT" :
                (in ? "INFLATE" : (ex ? "DEFLATE" : "CLOSED"));
            const char *state = (startup_step != STARTUP_DONE) ? startup_names[startup_step]
                              : (p->state == AIR_ABORT && c->abort_why) ? c->abort_why
                              : state_names[p->state];
            const char *phase = (startup_step != STARTUP_DONE) ? "" : phase_names[c->phase];

            int n = snprintf(msg + used, sizeof(msg) - used,
                "%sSensor%lu: raw=%ld %s%lu.%03lu kPa %s state=%s%s lv=%u%s in=%lu.%lus",
                i ? " | " : "",
                (unsigned long)(i + 1),
                (long)p->raw_adc,
                milli < 0 ? "-" : "",
                (unsigned long)(mag / 1000U),
                (unsigned long)(mag % 1000U),
                valve,
                state,
                phase,
                (unsigned)p->level,
                p->level ? trig_names[c->trigger] : "",
                (unsigned long)(p->inflate_total_ms / 1000U),
                (unsigned long)((p->inflate_total_ms % 1000U) / 100U));
            if (n < 0 || (unsigned)n >= sizeof(msg) - used) return;
            used += (unsigned)n;
        }
        if (deflate_all) {
            int n = snprintf(msg + used, sizeof(msg) - used, " | DEFLATE_ALL");
            if (n < 0 || (unsigned)n >= sizeof(msg) - used) return;
            used += (unsigned)n;
        }
        {
            /* Largest sudden drop of the head sensor since the last line (to tune HEAD_LIFT_DROP_KPA). */
            uint32_t milli = (uint32_t)((float)head_drop_max / pins[HEAD_SENSOR_CH].scale);
            int n = snprintf(msg + used, sizeof(msg) - used, " | headdrop=%lu.%03lukPa",
                             (unsigned long)(milli / 1000U), (unsigned long)(milli % 1000U));
            if (n < 0 || (unsigned)n >= sizeof(msg) - used) return;
            used += (unsigned)n;
        }
        {
            /* Commanded pump outputs. */
            bool pin = (INFLATE_PUMP_GPIO_Port->ODR & INFLATE_PUMP_Pin) != 0;
            bool pout = (DEFLATE_PUMP_GPIO_Port->ODR & DEFLATE_PUMP_Pin) != 0;
            int n = snprintf(msg + used, sizeof(msg) - used, " | pump=%s",
                             pin ? (pout ? "IN+OUT" : "IN") : (pout ? "OUT" : "OFF"));
            if (n < 0 || (unsigned)n >= sizeof(msg) - used) return;
            used += (unsigned)n;
        }
#endif

        if (used + 2U < sizeof(msg)) {
            msg[used++] = '\r';
            msg[used++] = '\n';
            if (CDC_Transmit_FS((uint8_t *)msg, (uint16_t)used) != USBD_BUSY) {
                last_log = HAL_GetTick();
                head_drop_max = 0;
#if AIR_CALIBRATION_MODE
                // Start a new average only once this one was actually sent.
                memset(cal_sum, 0, sizeof(cal_sum));
                memset(cal_n, 0, sizeof(cal_n));
#endif
            }
        }
    }
}
