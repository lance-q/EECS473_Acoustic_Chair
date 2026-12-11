#include "fsr.h"
#include "transducer_config.h"
#if LAPTOP_LINK_USB
#include "usb_link.h"
#endif
#include <string.h>
#include <math.h>
#include <float.h>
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
    float state[2][2], history[FSR_HISTORY_SAMPLES];
    uint32_t previous_time, last_peak;
    unsigned history_index;
    float safe_value, bpm;
    /* Peak detector: trough while rising is awaited, candidate peak while a
     * fall is awaited (seeking_peak set). */
    float trough, candidate;
    uint32_t candidate_time;
    uint8_t initialized, have_peak, seeking_peak;
} FSR_State;
static FSR_State sensors[2];

typedef struct {
    uint32_t stamp, peak_stamp;
    uint16_t raw;
    uint8_t flags;
    int32_t filtered_milli, guarded_milli, bpm_milli, peak_value_milli;
} FSR_Sample;

static void resetFSR(FSR_State *fsr)
{
    /* Restart the detector; the next sample becomes the trough. */
    fsr->seeking_peak=0;
    fsr->trough=FLT_MAX;
    fsr->have_peak=0;
    fsr->bpm=-1.0f;
}

void FSR_Init(ADC_HandleTypeDef *hadc)
{
    adc=hadc;
#if FSR_OVERSAMPLING == 16U || FSR_OVERSAMPLING == 64U
    /* Re-apply the ADC configuration with oversampling enabled. Done here
     * rather than in MX_ADC1_Init so CubeMX regeneration does not remove it.
     * The ADC is disabled at this point (after calibration), as required. */
    if(adc) {
        adc->Init.OversamplingMode=ENABLE;
#if FSR_OVERSAMPLING == 16U
        adc->Init.Oversampling.Ratio=ADC_OVERSAMPLING_RATIO_16;
        adc->Init.Oversampling.RightBitShift=ADC_RIGHTBITSHIFT_4;
#else
        adc->Init.Oversampling.Ratio=ADC_OVERSAMPLING_RATIO_64;
        adc->Init.Oversampling.RightBitShift=ADC_RIGHTBITSHIFT_6;
#endif
        /* One software start runs the whole burst and returns the average. */
        adc->Init.Oversampling.TriggeredMode=ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
        adc->Init.Oversampling.OversamplingStopReset=ADC_REGOVERSAMPLING_CONTINUED_MODE;
        if(HAL_ADC_Init(adc)!=HAL_OK) adc->Init.OversamplingMode=DISABLE;
    }
#elif FSR_OVERSAMPLING != 0U
#error "FSR_OVERSAMPLING must be 0, 16 or 64"
#endif
    memset(sensors,0,sizeof(sensors));
    for(unsigned i=0;i<2;i++) resetFSR(&sensors[i]);
}
static float Filter(FSR_State *fsr, float input)
{   // Pass through two stage of filters
    for(unsigned stage=0; stage<2; stage++) {
        float output=sos[stage][0]*input+fsr->state[stage][0];
        fsr->state[stage][0]=sos[stage][1]*input-sos[stage][4]*output+fsr->state[stage][1];
        fsr->state[stage][1]=sos[stage][2]*input-sos[stage][5]*output;
        input=output;
    }
    return input;
}
HAL_StatusTypeDef FSR_ReadRaw(unsigned channel, uint16_t *raw)
{
    if(!adc || !raw || channel>=FSR_CHANNELS) return HAL_ERROR;

    ADC_ChannelConfTypeDef config={0};
    config.Channel=channel==0 ? FSR_L_ADC_CHANNEL : FSR_R_ADC_CHANNEL;
    config.Rank=ADC_REGULAR_RANK_1;
    config.SamplingTime=ADC_SAMPLETIME_247CYCLES_5;
    config.SingleDiff=ADC_SINGLE_ENDED;
    config.OffsetNumber=ADC_OFFSET_NONE;
    config.Offset=0;
    if(HAL_ADC_ConfigChannel(adc,&config)!=HAL_OK) return HAL_ERROR;

    // One software start: with oversampling the ADC returns the average of the burst.
    if(HAL_ADC_Start(adc)!=HAL_OK) return HAL_ERROR;
    HAL_StatusTypeDef status=HAL_ADC_PollForConversion(adc,10);
    if(status==HAL_OK) *raw=(uint16_t)HAL_ADC_GetValue(adc);
    if(HAL_ADC_Stop(adc)!=HAL_OK) status=HAL_ERROR;
    return status;
}

static void CaptureChannel(unsigned channel, FSR_Sample *sample)
{
    FSR_State *fsr = &sensors[channel];

    // Some flags for indicating capturing results.
    uint32_t stamp=HAL_GetTick(), raw=0, peak_stamp=0;
    float filtered=0, guarded=0, peak_value=0;
    unsigned ok=0, movement=0, peak=0;
    // Get raw values
    uint16_t value=0;
    ok=FSR_ReadRaw(channel,&value)==HAL_OK;
    raw=value;

    if(!ok){
        // Not okay, reset the fsr
        fsr->initialized=0;
        resetFSR(fsr);
    }
    else {
        uint32_t interval=stamp-fsr->previous_time;
        if(!fsr->initialized || interval<FSR_INTERVAL_MIN_MS || interval>FSR_INTERVAL_MAX_MS) {
            for(unsigned stage=0;stage<2;stage++)
                for(unsigned j=0;j<2;j++)fsr->state[stage][j]=initial_state[stage][j]*raw;
            for(unsigned j=0;j<FSR_HISTORY_SAMPLES;j++)fsr->history[j]=(float)raw;
            fsr->history_index=0;
            fsr->safe_value=(float)raw;
            resetFSR(fsr);
            fsr->initialized=1;
        }
        fsr->previous_time=stamp;
        filtered=Filter(fsr,(float)raw);
        movement=fabsf(filtered-fsr->history[fsr->history_index])>FSR_MOVEMENT_THRESHOLD;
        fsr->history[fsr->history_index]=filtered;
        fsr->history_index=(fsr->history_index+1)%FSR_HISTORY_SAMPLES;
        if(!movement)fsr->safe_value=filtered;
        guarded=fsr->safe_value;
        if(movement)resetFSR(fsr);
        else {
            if(fsr->have_peak && (uint32_t)(stamp-fsr->last_peak)>=15500U) resetFSR(fsr);
            if(guarded<FSR_PRESENCE_MIN) resetFSR(fsr);   // empty seat: no peaks
            else if(!fsr->seeking_peak) {
                // Follow the trough down; a rise of the prominence starts a peak.
                if(guarded<fsr->trough) fsr->trough=guarded;
                if(guarded-fsr->trough>=FSR_PEAK_PROMINENCE) {
                    fsr->seeking_peak=1;
                    fsr->candidate=guarded;
                    fsr->candidate_time=stamp;
                }
            }
            else {
                // Follow the peak up; a fall of the prominence confirms it.
                if(guarded>fsr->candidate) {
                    fsr->candidate=guarded;
                    fsr->candidate_time=stamp;
                }
                if((uint32_t)(stamp-fsr->candidate_time)>FSR_PEAK_MAX_DELAY_MS) {
                    fsr->seeking_peak=0;          // too old to report: start over
                    fsr->trough=guarded;
                }
                else if(fsr->candidate-guarded>=FSR_PEAK_PROMINENCE) {
                    uint32_t distance=fsr->candidate_time-fsr->last_peak;
                    if(!fsr->have_peak || distance>FSR_PEAK_MIN_INTERVAL_MS) {
                        peak=1;peak_stamp=fsr->candidate_time;peak_value=fsr->candidate;
                        if(fsr->have_peak && distance<15000U) {
                            float instant=60000.0f/distance;
                            fsr->bpm=fsr->bpm<0 ? instant : .7f*fsr->bpm+.3f*instant;
                        }
                        fsr->last_peak=peak_stamp;fsr->have_peak=1;
                    }
                    fsr->seeking_peak=0;
                    fsr->trough=guarded;
                }
            }
        }
    }
    sample->stamp=stamp;
    sample->raw=(uint16_t)raw;
    sample->flags=(uint8_t)(ok | (movement << 1) | (peak << 2));
    sample->filtered_milli=(int32_t)lroundf(filtered*1000);
    sample->guarded_milli=(int32_t)lroundf(guarded*1000);
    sample->bpm_milli=fsr->bpm<0 ? -1 : (int32_t)lroundf(fsr->bpm*1000);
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
#if LAPTOP_LINK_USB
    UsbLink_Write(frame,(uint32_t)(out-frame));
#endif
#if LAPTOP_LINK_UART
    HAL_UART_Transmit(uart,frame,(uint16_t)(out-frame),20);
#else
    (void)uart;
#endif
}
