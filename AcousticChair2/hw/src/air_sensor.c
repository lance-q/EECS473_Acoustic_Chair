#include "air_sensor.h"
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include "usbd_cdc_if.h"
// extern UART_HandleTypeDef huart2;
//1112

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
    uint32_t since;         // time entered current status
    uint32_t last_read;     // last time it successfully read HX710
    uint32_t hold_since;    // first time it reached target_kpa while inflating
    bool snoring;
    bool holding;           // whether the pressure is currently above the target while inflating
    bool discard;
    uint32_t count;         // number of samples collected
    float sum, low, high;
} Channel;

static Channel channels[AIR_CHANNELS];

#if AIR_CALIBRATION_MODE
// Sum and count of the valid raw samples since the last CAL log line, per channel.
static int64_t cal_sum[AIR_CHANNELS];
static uint32_t cal_n[AIR_CHANNELS];
#endif

static void delay_us(uint32_t us) { // delay in us
    uint32_t start = DWT->CYCCNT; // counts how many clock cycles the cpu has elapsed
    while ((uint32_t)(DWT->CYCCNT-start) < us * (SystemCoreClock/1000000U)) {}
}

static void close_both(uint32_t i) { // close both valve for one channel, set valve ctrl gpio low
    HAL_GPIO_WritePin(pins[i].ip, pins[i].in, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(pins[i].ep, pins[i].ex, GPIO_PIN_RESET);
}

static void settle(uint32_t i, uint32_t now) { // set to AIR_SETTLE state
    Channel *s = &channels[i];
    close_both(i);
    s->status.state = AIR_SETTLE;
    s->since = now;
    s->holding = false;
    s->count = 0;
    s->sum = 0;
    s->discard = true;
}

static float target_kpa(const Channel *s) { // get target_kpa
    return s->snoring ? SNORE_PRESSURE_KPA : REST_PRESSURE_KPA;
}

static void inflate(uint32_t i,uint32_t now) { // set to AIR_INFLATE state
    close_both(i);
    channels[i].status.state = AIR_INFLATE;
    channels[i].since = now;
    channels[i].holding = false;
    HAL_GPIO_WritePin(pins[i].ip, pins[i].in, GPIO_PIN_SET);
}

static void deflate(uint32_t i,uint32_t now) { // set to AIR_DEFLATE state
    close_both(i);
    channels[i].status.state = AIR_DEFLATE;
    channels[i].since = now;
    HAL_GPIO_WritePin(pins[i].ep, pins[i].ex, GPIO_PIN_SET);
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

void AirControl_Init(void) {
    memset(channels, 0, sizeof(channels));
    uint32_t now = HAL_GetTick();

    for(uint32_t i = 0; i < AIR_CHANNELS; i++) {
        channels[i].snoring = false;
        channels[i].last_read = now;
        settle(i, now);
    }
}

void AirControl_SetSnoring(uint32_t channel, bool snoring) { // set snoring to true if snoring is detected
    if(channel < AIR_CHANNELS) {
        channels[channel].snoring = snoring;
    }
}

const AirStatus *AirControl_Status(uint32_t i) { // get current channel status
    return i < AIR_CHANNELS ? &channels[i].status : 0;
}

static void consume(uint32_t i,float p,uint32_t now) { // state machine
    Channel *s = &channels[i];
    if(s->status.state == AIR_INFLATE) {
        if(p < target_kpa(s)) {
            s->holding = false;
            HAL_GPIO_WritePin(pins[i].ip, pins[i].in, GPIO_PIN_SET);
            return;
        }

        if(!s->holding) {
            s->holding = true;
            s->hold_since = now;
        }

        if((uint32_t)(now - s->hold_since) >= HIGH_PRESSURE_HOLD_MS) {
            settle(i,now); // target reached and held: close, let it settle, re-measure
        }

    } else if (s->status.state == AIR_MEASURE) {
        if(s->discard) { // discard the first pressure reading
            s->discard = false;
            return;
        }

        if(s->count == 0) {
            s->low = p;
            s->high = p;
            s->sum = 0;
        }

        if(p < s->low) {
            s->low = p;
        }

        if(p > s->high) {
            s->high = p;
        }

        s->sum += p;
        if(++s->count < PRESSURE_WINDOW_SAMPLES) return;

        float average = s->sum / s->count;
        s->count = 0;

        if((s->high - s->low) > PRESSURE_STABLE_RANGE_KPA) return;

        /* Below target: inflate up to it. Above target: one exhaust pulse,
           then settle and re-measure. Inside the deadband: hold.
           While snoring, overshoot above 1.0 is kept (no deflate) so the
           bladder only deflates once snoring stops, unless it is unsafe. */
        float target = target_kpa(s);
        float deflate_above = s->snoring ? MAX_PRESSURE_KPA : target + PRESSURE_DEADBAND_KPA;
        if(average < target - PRESSURE_DEADBAND_KPA) {
            inflate(i, now);
        } else if (average > deflate_above) {
            deflate(i, now);
        } else {
            close_both(i);
        }
    }
}

void AirControl_Update(void) {
    uint32_t now = HAL_GetTick();

    /* Service all valve deadlines before reading any converter. */
    for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
        Channel *s = &channels[i];
        if (s->status.state == AIR_DEFLATE && (uint32_t)(now - s->since) >= DEFLATE_PULSE_MS) settle(i, now);
        if (s->status.state == AIR_INFLATE && (uint32_t)(now - s->since) >= INFLATE_TIMEOUT_MS) settle(i, now);
        if (s->status.state == AIR_SETTLE && (uint32_t)(now - s->since) >= PRESSURE_SETTLE_MS) s->status.state = AIR_MEASURE;
        if (!s->status.fault && (uint32_t)(now - s->last_read) >= SENSOR_TIMEOUT_MS) {
            settle(i, now);
            s->status.fault = 1;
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
            settle(i, now);
            s->status.fault = 1;
            continue;
        }

        s->status.raw_adc = raw;
        s->status.pressure_kpa = (raw - pins[i].offset) / (pins[i].scale * 1000.0f);
#if AIR_CALIBRATION_MODE
        cal_sum[i] += raw;
        cal_n[i]++;
#endif
        if (s->status.fault) {
            s->status.fault = 0;
            settle(i, now);
            continue;
        }
#if AIR_CALIBRATION_MODE
        (void)consume;  // controller disabled: consume() is the only thing that opens valves
#else
        consume(i, s->status.pressure_kpa, now);
#endif
    }

    /* Log all channels on one line once per second over USB CDC. */
    static uint32_t last_log = 0;
    if ((uint32_t)(HAL_GetTick() - last_log) >= 1000U) {
        static char msg[256];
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
        for (uint32_t i = 0; i < AIR_CHANNELS; i++) {
            AirStatus *p = &channels[i].status;
            int32_t milli = (int32_t)(p->pressure_kpa * 1000.0f);
            uint32_t mag = (uint32_t)(milli < 0 ? -milli : milli);

            /* Report commanded GPIO output levels, not the phase variable. */
            bool in = (pins[i].ip->ODR & pins[i].in) != 0;
            bool ex = (pins[i].ep->ODR & pins[i].ex) != 0;
            const char *state = p->fault ? "FAULT" :
                (in ? "INFLATE" : (ex ? "DEFLATE" : "CLOSED"));

            int n = snprintf(msg + used, sizeof(msg) - used,
                "%sSensor%lu: raw=%ld %s%lu.%03lu kPa %s",
                i ? " | " : "",
                (unsigned long)(i + 1),
                (long)p->raw_adc,
                milli < 0 ? "-" : "",
                (unsigned long)(mag / 1000U),
                (unsigned long)(mag % 1000U),
                state);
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

