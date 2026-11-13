#include "fsr.h"
#include <string.h>
#include <math.h>
/* Fourth-order Butterworth low-pass, 0.4 Hz cutoff at 120 samples/s. */
static const float sos[2][6] = {
    {1.170289825342e-08f, 2.340579650685e-08f, 1.170289825342e-08f, 1.000000000000e+00f, -1.961607646507e+00f, 9.620379538530e-01f},
    {1.000000000000e+00f, 2.000000000000e+00f, 1.000000000000e+00f, 1.000000000000e+00f, -1.983663657334e+00f, 9.840988029895e-01f}
};
static const float initial_state[2][2] = {
    {1.087747108605e-04f, -1.046449560012e-04f},
    {9.998912135865e-01f, -9.839900165760e-01f}
};

static ADC_HandleTypeDef *adc;
typedef struct {
float state[2][2], history[FSR_HISTORY_SAMPLES], window[FSR_PEAK_WINDOW_SAMPLES];
uint32_t times[FSR_PEAK_WINDOW_SAMPLES];
uint32_t previous_time, last_peak;
unsigned history_index, window_count;
float safe_value, bpm;
uint8_t initialized, have_peak;

} FSR_State;
static FSR_State sensors[2];

typedef struct {
    uint32_t stamp, peak_stamp;
    uint16_t raw;
    uint8_t flags;
    int32_t filtered_milli, guarded_milli, bpm_milli, peak_value_milli;
} FSR_Sample;

static void ResetDetector(FSR_State *detector)
{
    detector->window_count=0;
    detector->have_peak=0;
    detector->bpm=-1.0f;
}
void FSR_Init(ADC_HandleTypeDef *hadc)
{
    adc=hadc;
    memset(sensors,0,sizeof(sensors));
    for(unsigned i=0;i<2;i++)ResetDetector(&sensors[i]);
}
static float Filter(FSR_State *detector,float input)
{
    for(unsigned stage=0;stage<2;stage++) {
        float output=sos[stage][0]*input+detector->state[stage][0];
        detector->state[stage][0]=sos[stage][1]*input-sos[stage][4]*output+detector->state[stage][1];
        detector->state[stage][1]=sos[stage][2]*input-sos[stage][5]*output;
        input=output;
    }
    return input;
}
static void CaptureChannel(unsigned channel, FSR_Sample *sample)
{
    FSR_State *detector=&sensors[channel];
    ADC_ChannelConfTypeDef config={0};
    config.Channel=channel==0 ? ADC_CHANNEL_5 : ADC_CHANNEL_9;
    config.Rank=ADC_REGULAR_RANK_1;
    config.SamplingTime=ADC_SAMPLETIME_247CYCLES_5;
    config.SingleDiff=ADC_SINGLE_ENDED;
    config.OffsetNumber=ADC_OFFSET_NONE;
    config.Offset=0;
    HAL_StatusTypeDef configured=adc ? HAL_ADC_ConfigChannel(adc,&config) : HAL_ERROR;
    uint32_t stamp=HAL_GetTick(), raw=0, peak_stamp=0;
    float filtered=0, guarded=0, peak_value=0;
    unsigned ok=0, movement=0, peak=0;
    if(configured==HAL_OK && HAL_ADC_Start(adc)==HAL_OK) {
        if(HAL_ADC_PollForConversion(adc,10)==HAL_OK) {
            raw=HAL_ADC_GetValue(adc);ok=1;
        }
        if(HAL_ADC_Stop(adc)!=HAL_OK)ok=0;
    }
    if(!ok) {detector->initialized=0;ResetDetector(detector);}
    else {
        uint32_t interval=stamp-detector->previous_time;
        if(!detector->initialized || interval<FSR_INTERVAL_MIN_MS || interval>FSR_INTERVAL_MAX_MS) {
            for(unsigned stage=0;stage<2;stage++)
                for(unsigned j=0;j<2;j++)detector->state[stage][j]=initial_state[stage][j]*raw;
            for(unsigned j=0;j<FSR_HISTORY_SAMPLES;j++)detector->history[j]=(float)raw;
            detector->history_index=0;detector->safe_value=(float)raw;
            ResetDetector(detector);detector->initialized=1;
        }
        detector->previous_time=stamp;
        filtered=Filter(detector,(float)raw);
        movement=fabsf(filtered-detector->history[detector->history_index])>FSR_MOVEMENT_THRESHOLD;
        detector->history[detector->history_index]=filtered;
        detector->history_index=(detector->history_index+1)%FSR_HISTORY_SAMPLES;
        if(!movement)detector->safe_value=filtered;
        guarded=detector->safe_value;
        if(movement)ResetDetector(detector);
        else {
            if(detector->have_peak && (uint32_t)(stamp-detector->last_peak)>=15500U)ResetDetector(detector);
            if(detector->window_count==FSR_PEAK_WINDOW_SAMPLES) {
                memmove(detector->window,detector->window+1,(FSR_PEAK_WINDOW_SAMPLES-1U)*sizeof(float));
                memmove(detector->times,detector->times+1,(FSR_PEAK_WINDOW_SAMPLES-1U)*sizeof(uint32_t));
                detector->window_count=FSR_PEAK_WINDOW_SAMPLES-1U;
            }
            detector->window[detector->window_count]=guarded;detector->times[detector->window_count]=stamp;detector->window_count++;
            if(detector->window_count==FSR_PEAK_WINDOW_SAMPLES) {
                float center=detector->window[FSR_PEAK_RADIUS_SAMPLES], left=detector->window[0],
                      right=detector->window[FSR_PEAK_RADIUS_SAMPLES+1U];
                unsigned maximum=1;
                for(unsigned j=0;j<FSR_PEAK_WINDOW_SAMPLES;j++) {
                    /* Select the last sample of a flat peak at high sample rates. */
                    if((j<FSR_PEAK_RADIUS_SAMPLES && detector->window[j]>center) ||
                       (j>FSR_PEAK_RADIUS_SAMPLES && detector->window[j]>=center))maximum=0;
                    if(j<FSR_PEAK_RADIUS_SAMPLES && detector->window[j]<left)left=detector->window[j];
                    if(j>FSR_PEAK_RADIUS_SAMPLES && detector->window[j]<right)right=detector->window[j];
                }
                uint32_t distance=detector->times[FSR_PEAK_RADIUS_SAMPLES]-detector->last_peak;
                if(maximum && center-left>=FSR_MIN_LOCAL_HEIGHT && center-right>=FSR_MIN_LOCAL_HEIGHT &&
                   (!detector->have_peak || distance>800U)) {
                    peak=1;peak_stamp=detector->times[FSR_PEAK_RADIUS_SAMPLES];peak_value=center;
                    if(detector->have_peak && distance<15000U) {
                        float instant=60000.0f/distance;
                        detector->bpm=detector->bpm<0 ? instant : .7f*detector->bpm+.3f*instant;
                    }
                    detector->last_peak=peak_stamp;detector->have_peak=1;
                }
            }
        }
    }
    sample->stamp=stamp;
    sample->raw=(uint16_t)raw;
    sample->flags=(uint8_t)(ok | (movement << 1) | (peak << 2));
    sample->filtered_milli=(int32_t)lroundf(filtered*1000);
    sample->guarded_milli=(int32_t)lroundf(guarded*1000);
    sample->bpm_milli=detector->bpm<0 ? -1 : (int32_t)lroundf(detector->bpm*1000);
    sample->peak_stamp=peak_stamp;
    sample->peak_value_milli=(int32_t)lroundf(peak_value*1000);
}

static void PutU16(uint8_t **out, uint16_t value)
{
    *(*out)++=(uint8_t)value;
    *(*out)++=(uint8_t)(value >> 8);
}

static void PutU32(uint8_t **out, uint32_t value)
{
    PutU16(out,(uint16_t)value);
    PutU16(out,(uint16_t)(value >> 16));
}

/* CRC-16/CCITT-FALSE, covering the header and payload. */
static uint16_t FrameCrc(const uint8_t *data, unsigned length)
{
    uint16_t crc=0xffffU;
    while(length--) {
        crc^=(uint16_t)*data++ << 8;
        for(unsigned bit=0;bit<8;bit++)
            crc=(uint16_t)((crc & 0x8000U) ? (crc << 1) ^ 0x1021U : crc << 1);
    }
    return crc;
}

void FSR_CaptureAndSend(UART_HandleTypeDef *uart,uint32_t seq)
{
    FSR_Sample samples[2];
    CaptureChannel(0,&samples[0]);
    CaptureChannel(1,&samples[1]);

    /* Little-endian frame: magic, version, sequence, two 27-byte samples, CRC. */
    uint8_t frame[2U+1U+4U+2U*27U+2U], *out=frame;
    *out++=0xa5U;
    *out++=0x5aU;
    *out++=1U;
    PutU32(&out,seq);
    for(unsigned i=0;i<2;i++) {
        PutU32(&out,samples[i].stamp);
        PutU16(&out,samples[i].raw);
        *out++=samples[i].flags;
        PutU32(&out,(uint32_t)samples[i].filtered_milli);
        PutU32(&out,(uint32_t)samples[i].guarded_milli);
        PutU32(&out,(uint32_t)samples[i].bpm_milli);
        PutU32(&out,samples[i].peak_stamp);
        PutU32(&out,(uint32_t)samples[i].peak_value_milli);
    }
    uint16_t crc=FrameCrc(frame,(unsigned)(out-frame));
    PutU16(&out,crc);
    HAL_UART_Transmit(uart,frame,(uint16_t)(out-frame),20);
}
