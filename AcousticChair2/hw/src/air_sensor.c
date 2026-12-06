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

typedef struct {
    AirStatus status;
    uint32_t since;         // time (HAL_GetTick) when the current state was entered
    uint32_t last_read;     // last time it successfully read HX710

    // Startup: first raw reading, reference for the startup over-inflation limit.
    int32_t startup_ref_raw;
    bool startup_ref_ok;

    // INIT: raw baseline (the "0") taken each time the channel enters INIT.
    int32_t zero_for_init;  // averaged raw value, valid once zero_ready is true
    int64_t zero_sum;       // sum of the raw samples collected so far
    uint32_t zero_n;        // number of raw samples collected so far
    bool zero_ready;        // baseline recorded for this INIT

    // INFLATE: set at the moment INFLATE starts.
    int32_t drift;          // raw - zero_for_init at that moment (how far the reading moved during INIT)
    int32_t start_raw;      // raw at that moment; the INFLATE safety limit is measured from it
    int32_t target_raw;     // INFLATE stops once raw reaches this
    uint32_t inflate_ms;    // how long the last INFLATE took; DEFLATE lasts this long
    uint32_t stabilize_ms;  // how long the current STABILIZE lasts

    // ABORT: why the cycle was aborted and how long to deflate before INIT.
    uint32_t abort_ms;
    const char *abort_why;  // "ABORT_TIMEOUT" or "ABORT_SENSOR", shown in the log
} Channel;



static Channel channels[AIR_CHANNELS];

static float inflate_delta_kpa = INFLATE_DELTA_KPA;   // INFLATE target above the snore-time raw, adjustable

// Turn-taking after startup: only channels[active_ch] may leave INIT.
static uint32_t active_ch = 0;
static bool active_started = false;     // the active channel has left INIT during this turn

#if AIR_SNORE_TRIGGER
#if AIR_CHANNELS < 3
#error "Snore-driven mode uses channels 0 and 2."
#endif
// Which side(s) started the running cycle; decides when its HOLD ends.
typedef enum { TRIG_LEFT, TRIG_RIGHT, TRIG_BOTH } SnoreTrigger;

static bool snore_left = false;         // latest snore flags, set by AirControl_SetSnoreSide()
static bool snore_right = false;
static bool bladder_busy = false;       // a channel has left INIT and is not back in INIT yet
static uint32_t busy_ch = 0;            // that channel (valid while bladder_busy)
static SnoreTrigger busy_trigger = TRIG_LEFT;   // what started it; fixed until bladder_busy is cleared
#endif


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

static void close_both(uint32_t i) { // close both valve for one channel, set valve ctrl gpio low
    HAL_GPIO_WritePin(pins[i].ip, pins[i].in, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(pins[i].ep, pins[i].ex, GPIO_PIN_RESET);
}

static void open_inflate(uint32_t i) { // only the inflate valve open
    close_both(i);
    HAL_GPIO_WritePin(pins[i].ip, pins[i].in, GPIO_PIN_SET);
}

static void open_deflate(uint32_t i) { // only the deflate valve open
    close_both(i);
    HAL_GPIO_WritePin(pins[i].ep, pins[i].ex, GPIO_PIN_SET);
}

/*************************** per-channel state cycle **************************/
/*              INIT -> INFLATE -> HOLD -> DEFLATE -> INIT -> ...             */

static void set_init(uint32_t i, uint32_t now) { // set to AIR_INIT state, valves closed
    Channel *s = &channels[i];
    close_both(i);
    s->status.state = AIR_INIT;
    s->since = now;
    s->zero_sum = 0;            // a new baseline is recorded on every entry to INIT
    s->zero_n = 0;
    s->zero_ready = false;
#if AIR_SNORE_TRIGGER
    if (bladder_busy && busy_ch == i) bladder_busy = false;    // its cycle is over: a new one may start
#endif
}

static void set_inflate(uint32_t i, uint32_t now) { // set to AIR_INFLATE state, inflate valve open
    open_inflate(i);
    channels[i].status.state = AIR_INFLATE;
    channels[i].since = now;
}

static void set_hold(uint32_t i, uint32_t now) { // set to AIR_HOLD state, valves closed
    close_both(i);
    channels[i].status.state = AIR_HOLD;
    channels[i].since = now;
}

static void set_stabilize(uint32_t i, uint32_t now, uint32_t ms) { // set to AIR_STABILIZE for ms, valves closed
    close_both(i);
    channels[i].status.state = AIR_STABILIZE;
    channels[i].since = now;
    channels[i].stabilize_ms = ms;
}

static void set_deflate(uint32_t i, uint32_t now) { // set to AIR_DEFLATE state, deflate valve open
    open_deflate(i);
    channels[i].status.state = AIR_DEFLATE;
    channels[i].since = now;
}

static void set_abort(uint32_t i, uint32_t now, uint32_t deflate_ms, const char *why) { // set to AIR_ABORT
    Channel *s = &channels[i];
    if (deflate_ms) open_deflate(i); else close_both(i);    // nothing to let out: valves closed
    s->status.state = AIR_ABORT;
    s->since = now;
    s->abort_ms = deflate_limit(deflate_ms);
    s->abort_why = why;
}

/* Sensor fault: let out what this cycle has put in so far, then INIT.
   The deflate time is worked out from the state the fault happened in. */
static void abort_on_fault(uint32_t i, uint32_t now) {
    Channel *s = &channels[i];
    uint32_t in_state = now - s->since;

    switch (s->status.state) {
    case AIR_INIT:      // nothing inflated in this cycle
        set_abort(i, now, 0, "ABORT_SENSOR");
        break;
    case AIR_INFLATE:   // let out what went in so far
        s->inflate_ms = in_state;
        set_abort(i, now, in_state, "ABORT_SENSOR");
        break;
    case AIR_HOLD:      // let out the whole last inflation
        set_abort(i, now, s->inflate_ms, "ABORT_SENSOR");
        break;
    case AIR_DEFLATE:   // ignored: DEFLATE is timed and never looks at the sensor,
        break;          // it finishes after inflate_ms as usual (fault stays flagged)
    case AIR_ABORT:     // already letting air out
        break;
    case AIR_STABILIZE: // ignored: valves are closed and it only waits, it finishes as usual
        break;          // (fault stays flagged; INIT then waits for the sensor to recover)
    }
}

/********************************** startup ***********************************/
/* Runs once before the per-channel cycle starts, without blocking:
     1. all inflate valves open   for INITIAL_VALVE_INFLATE_DURATION
     2. all valves closed         for INITIAL_USER_WAIT_DURATION (user lies down)
     3. all deflate valves open   for INITIAL_VALVE_DEFLATE_DURATION
     4. every channel in STABILIZE for INITIAL_STABILIZE_DURATION (valves closed)
   then every channel starts its cycle in AIR_INIT.
   Each step only records its start time; startup_update() is called from
   AirControl_Update() and moves on once the time has passed. */

typedef enum {
    STARTUP_INFLATE,
    STARTUP_WAIT_USER,
    STARTUP_DEFLATE,
    STARTUP_DONE
} StartupStep;

static StartupStep startup_step = STARTUP_DONE;
static uint32_t startup_since;      // time the current startup step began

static void startup_update(uint32_t now) {
    uint32_t elapsed = now - startup_since;

    switch (startup_step) {
    case STARTUP_INFLATE:
        if (elapsed < INITIAL_VALVE_INFLATE_DURATION) return;
        for (uint32_t i = 0; i < AIR_CHANNELS; i++) close_both(i);
        startup_step = STARTUP_WAIT_USER;
        break;

    case STARTUP_WAIT_USER:
        if (elapsed < INITIAL_USER_WAIT_DURATION) return;
        for (uint32_t i = 0; i < AIR_CHANNELS; i++) open_deflate(i);
        startup_step = STARTUP_DEFLATE;
        break;

    case STARTUP_DEFLATE:
        if (elapsed < INITIAL_VALVE_DEFLATE_DURATION) return;
        for (uint32_t i = 0; i < AIR_CHANNELS; i++) set_stabilize(i, now, INITIAL_STABILIZE_DURATION);
        startup_step = STARTUP_DONE;
        break;

    default:
        return;
    }
    startup_since = now;
}

// return true if the 24-bit data in ith HX710 is ready and read that data
static bool read_ready(uint32_t i, int32_t *raw) {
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
/**************************** air_sensor interface ****************************/

void AirSensor_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; // enable trace so that we can use DWT
    DWT->CYCCNT = 0;                                // counter initialized to 0
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;            // enable cycle counter (increment 1 for each CPU clock cycle)

    for(uint32_t i = 0; i < AIR_CHANNELS; i++) {
        close_both(i);
        HAL_GPIO_WritePin(pins[i].cp, pins[i].c, GPIO_PIN_RESET);
    }
}
#if !AIR_SNORE_TRIGGER
/* Timed mode: pass the turn on to the next channel once the active one has finished its
   cycle (it is back in INIT), or right away if it cannot start one. */
static void turn_update(void) {
    if (startup_step != STARTUP_DONE) return;

    const Channel *a = &channels[active_ch];
    if (a->status.state != AIR_INIT) return;            // its cycle is still running

    bool done = active_started;                         // left INIT and came back: cycle finished
    bool cannot_start = a->status.fault != 0;           // sensor fault: would wait in INIT forever
    if (done || cannot_start) {
        active_ch = (active_ch + 1U) % AIR_CHANNELS;
        active_started = false;
    }
}
#endif

void AirControl_Init(void) { // non-blocking: starts the startup sequence and returns
    memset(channels, 0, sizeof(channels));
    active_ch = 0;
    active_started = false;
    uint32_t now = HAL_GetTick();

#if AIR_SNORE_TRIGGER
    snore_left = false;
    snore_right = false;
    bladder_busy = false;
#endif

    for(uint32_t i = 0; i < AIR_CHANNELS; i++) {
        channels[i].last_read = now;
        set_init(i, now);
    }

#if AIR_CALIBRATION_MODE || !AIR_STARTUP_ENABLE
    startup_step = STARTUP_DONE;    // calibration (never open a valve) or startup sequence disabled
#else
    for(uint32_t i = 0; i < AIR_CHANNELS; i++) open_inflate(i);
    startup_step = STARTUP_INFLATE;
#endif
    startup_since = now;
}

bool AirControl_StartupDone(void) { // true once the startup sequence has finished
    return startup_step == STARTUP_DONE;
}

bool AirControl_SetInflateDelta(float kpa) { // used from the next snore detection on
    if (!(kpa > 0.0f && kpa < MAX_RISE_KPA)) return false;
    inflate_delta_kpa = kpa;
    return true;
}

float AirControl_GetInflateDelta(void) {
    return inflate_delta_kpa;
}

void AirControl_SetSnoreSide(bool left, bool right) { // latest snore flag of each side (with its hold)
#if AIR_SNORE_TRIGGER
    snore_left = left;
    snore_right = right;
#else
    (void)left;
    (void)right;
#endif
}

#if AIR_SNORE_TRIGGER
/* Channel a new cycle would use for the current snore flags, and what starts it:
   left only -> 0, right only -> 2, both -> 0. False if no side is snoring. */
static bool snore_request(uint32_t *ch, SnoreTrigger *trig) {
    if (snore_left && snore_right) { *ch = 0U; *trig = TRIG_BOTH;  return true; }
    if (snore_left)                { *ch = 0U; *trig = TRIG_LEFT;  return true; }
    if (snore_right)               { *ch = 2U; *trig = TRIG_RIGHT; return true; }
    return false;
}

/* HOLD lasts while the side(s) that started the cycle still snore. */
static bool trigger_still_snoring(SnoreTrigger trig) {
    switch (trig) {
    case TRIG_LEFT:  return snore_left;
    case TRIG_RIGHT: return snore_right;
    case TRIG_BOTH:  return snore_left || snore_right;  // deflate only once both sides have stopped
    }
    return false;
}
#endif

const AirStatus *AirControl_Status(uint32_t i) { // get current channel status
    return i < AIR_CHANNELS ? &channels[i].status : 0;
}
/* One new reading (s->status.raw_adc) for channel i.
   Only called after startup and while the sensor is healthy. */
static void channel_step(uint32_t i, uint32_t now) {
    Channel *s = &channels[i];

    switch (s->status.state) {
    case AIR_INIT:
        /* 1. Right at the start of INIT: average the first ZERO_SAMPLES raw values
              into zero_for_init. */
        if (!s->zero_ready) {
            s->zero_sum += s->status.raw_adc;
            if (++s->zero_n < ZERO_SAMPLES) break;

            s->zero_for_init = (int32_t)(s->zero_sum / (int64_t)s->zero_n);
            s->zero_ready = true;
        }

        /* 2. Stay in INIT until INIT has lasted INIT_SETTLE_MS and
              - AIR_SNORE_TRIGGER = 1: no bladder is busy and the snore flags pick this channel
                (re-checked on every reading until the cycle actually starts);
              - AIR_SNORE_TRIGGER = 0: it is this channel's turn. */
        if ((uint32_t)(now - s->since) < INIT_SETTLE_MS) break;
#if AIR_SNORE_TRIGGER
        uint32_t want_ch;
        SnoreTrigger trig;
        if (bladder_busy) break;
        if (!snore_request(&want_ch, &trig) || want_ch != i) break; // Will only proceed if snoring is detected
#else
        if (i != active_ch) break;
#endif

        /* 3. Start inflating. At this moment:
                drift  = raw - zero_for_init
                target = zero_for_init + drift + delta (inflate_delta_kpa, in raw counts) */
        {
            int32_t delta_raw = kpa_to_raw(i, inflate_delta_kpa);
            s->drift = s->status.raw_adc - s->zero_for_init;
            s->target_raw = s->zero_for_init + s->drift + delta_raw;
            s->start_raw = s->status.raw_adc;
            set_inflate(i, now);
#if AIR_SNORE_TRIGGER
            bladder_busy = true;    // cleared when this channel enters INIT again
            busy_ch = i;
            busy_trigger = trig;    // fixed for this cycle: decides when HOLD ends
#else
            active_started = true;
#endif
        }
        break;

    case AIR_INFLATE: {
        bool reached = s->status.raw_adc >= s->target_raw;          // target set when INFLATE started
        bool too_high = s->status.raw_adc - s->start_raw > kpa_to_raw(i, MAX_RISE_KPA);   // safety: rise during this INFLATE
        if (reached || too_high) {
            s->inflate_ms = now - s->since;     // how long the inflate valve was open
            set_hold(i, now);
        }
        break;
    }
    case AIR_HOLD:
#if AIR_SNORE_TRIGGER
        if (!trigger_still_snoring(busy_trigger)) set_deflate(i, now);  // snoring stopped: deflate for inflate_ms
#endif                                          // timed mode: ends after HOLD_DURATION_MS, see AirControl_Update()
        break;

    case AIR_STABILIZE: // ends after stabilize_ms, see AirControl_Update() -> set_init(i, now)
    case AIR_ABORT:     // ends after abort_ms, see AirControl_Update() -> set_init(i, now)
    case AIR_DEFLATE:   // ends after inflate_ms, see AirControl_Update() -> set_init(i, now)
        break;
    }
}

void AirControl_Update(void) {
    uint32_t now = HAL_GetTick();

    if (startup_step != STARTUP_DONE) startup_update(now);

    /* Time-based checks before reading any converter. */
    for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
        Channel *s = &channels[i];
        if (startup_step == STARTUP_DONE && s->status.state == AIR_INFLATE &&
            (uint32_t)(now - s->since) >= INFLATE_TIMEOUT_MS) {
            s->inflate_ms = now - s->since;     // how long the inflate valve was open
            set_abort(i, now, s->inflate_ms, "ABORT_TIMEOUT");  // safety: let out what went in, then INIT
        }
#if !AIR_SNORE_TRIGGER
        if (startup_step == STARTUP_DONE && s->status.state == AIR_HOLD &&
            (uint32_t)(now - s->since) >= HOLD_DURATION_MS) {
            set_deflate(i, now);    // timed mode: held long enough, deflate for inflate_ms
        }
#endif
        if (startup_step == STARTUP_DONE && s->status.state == AIR_DEFLATE &&
            (uint32_t)(now - s->since) >= deflate_limit(s->inflate_ms)) {
            set_stabilize(i, now, STABILIZE_MS);  // deflated as long as it inflated: let the reading settle
        }
        if (startup_step == STARTUP_DONE && s->status.state == AIR_STABILIZE &&
            (uint32_t)(now - s->since) >= s->stabilize_ms) {
            set_init(i, now);   // settled: back to INIT (new baseline)
        }
        if (startup_step == STARTUP_DONE && s->status.state == AIR_ABORT &&
            (uint32_t)(now - s->since) >= s->abort_ms) {
            set_init(i, now);   // aborted cycle has let its air out: back to INIT (new baseline)
        }
        if (!s->status.fault && (uint32_t)(now - s->last_read) >= SENSOR_TIMEOUT_MS) {
            s->status.fault = 1;    // no reading for too long
            if (startup_step == STARTUP_DONE) abort_on_fault(i, now);
        }
    }

    for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
        Channel *s = &channels[i];
        int32_t raw;
        if (!read_ready(i, &raw)) continue;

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
            // DEFLATE, STABILIZE and ABORT finish first (they then go on to INIT);
            // otherwise restart this channel from INIT with a fresh baseline.
            if (startup_step == STARTUP_DONE && s->status.state != AIR_ABORT &&
                s->status.state != AIR_DEFLATE && s->status.state != AIR_STABILIZE) set_init(i, now);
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
                close_both(i);
            }
            continue;
        }

#if AIR_CALIBRATION_MODE
        (void)channel_step;     // controller disabled: valves never open
#else
        channel_step(i, now);
#endif
    }

#if !AIR_SNORE_TRIGGER
    turn_update();
#endif

    /* Log all channels on one line once per second over USB CDC. */
    static uint32_t last_log = 0;
    if ((uint32_t)(HAL_GetTick() - last_log) >= 1000U) {
        static char msg[320];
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
           shows the startup step instead (the cycle has not started yet). */
        static const char *const state_names[] = {"INIT", "INFLATE", "HOLD", "DEFLATE", "ABORT", "STABILIZE"};
        static const char *const startup_names[] = {"START_INFLATE", "START_WAIT", "START_DEFLATE", "DONE"};

        for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
            AirStatus *p = &channels[i].status;
            int32_t milli = (int32_t)(p->pressure_kpa * 1000.0f);
            uint32_t mag = (uint32_t)(milli < 0 ? -milli : milli);

            /* Report commanded GPIO output levels, not the phase variable. */
            bool in = (pins[i].ip->ODR & pins[i].in) != 0;
            bool ex = (pins[i].ep->ODR & pins[i].ex) != 0;
            const char *valve = p->fault ? "FAULT" :
                (in ? "INFLATE" : (ex ? "DEFLATE" : "CLOSED"));
            const char *state = (startup_step != STARTUP_DONE) ? startup_names[startup_step]
                              : (p->state == AIR_ABORT && channels[i].abort_why) ? channels[i].abort_why
                              : state_names[p->state];

            int n = snprintf(msg + used, sizeof(msg) - used,
                "%sSensor%lu: raw=%ld %s%lu.%03lu kPa %s state=%s",
                i ? " | " : "",
                (unsigned long)(i + 1),
                (long)p->raw_adc,
                milli < 0 ? "-" : "",
                (unsigned long)(mag / 1000U),
                (unsigned long)(mag % 1000U),
                valve,
                state);
            if (n < 0 || (unsigned)n >= sizeof(msg) - used) return;
            used += (unsigned)n;
        }
        if (startup_step == STARTUP_DONE) {
#if AIR_SNORE_TRIGGER
            static const char *const trig_names[] = {"L", "R", "LR"};
            int n = bladder_busy
                ? snprintf(msg + used, sizeof(msg) - used, " | busy=Sensor%lu(%s)",
                           (unsigned long)(busy_ch + 1U), trig_names[busy_trigger])
                : snprintf(msg + used, sizeof(msg) - used, " | busy=-");
#else
            int n = snprintf(msg + used, sizeof(msg) - used, " | turn=Sensor%lu", (unsigned long)(active_ch + 1U));
#endif
            if (n < 0 || (unsigned)n >= sizeof(msg) - used) return;
            used += (unsigned)n;
        }
#endif

        if (used + 2U < sizeof(msg)) {
            msg[used++] = '\r';
            msg[used++] = '\n';
            if (CDC_Transmit_FS((uint8_t *)msg, (uint16_t)used) != USBD_BUSY) {
                last_log = HAL_GetTick();
#if AIR_CALIBRATION_MODE
                // Start a new average only once this one was actually sent.
                memset(cal_sum, 0, sizeof(cal_sum));
                memset(cal_n, 0, sizeof(cal_n));
#endif
            }
        }
    }
}

