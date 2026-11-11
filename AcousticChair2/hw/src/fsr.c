#include "fsr.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
static const float sos[2][6] = {
    {1.329372889875e-05f, 2.658745779751e-05f, 1.329372889875e-05f, 1.000000000000e+00f, -1.778313488139e+00f, 7.924474718329e-01f},
    {1.000000000000e+00f, 2.000000000000e+00f, 1.000000000000e+00f, 1.000000000000e+00f, -1.893415601023e+00f, 9.084644129493e-01f}
};
static const float initial_state[2][2] = {
    {3.748909252800e-03f, -2.968054512471e-03f},
    {9.962377970183e-01f, -9.047022099676e-01f}
};

static ADC_HandleTypeDef *adc;
typedef struct {
    float state[2][2], history[10], window[21];
    uint32_t times[21];
    uint32_t previous_time, last_peak;
    unsigned history_index, window_count;
    float safe_value, bpm;
    uint8_t initialized, have_peak;
} FSR; 
static FSR sensors[2]; // Two sensors we have

static void resetFSR(FSR *fsr)
{
    fsr->window_count=0;
    fsr->have_peak=0;
    fsr->bpm=-1.0f;
}
void FSR_Init(ADC_HandleTypeDef *hadc)
{
    adc=hadc;
    memset(sensors,0,sizeof(sensors));
    for(unsigned i=0;i<2;i++)resetFSR(&sensors[i]);
}
static float Filter(FSR *fsr, float input)
{   // Pass through two stage of filters
    for(unsigned stage=0; stage<2; stage++) {
        float output=sos[stage][0]*input+fsr->state[stage][0];
        fsr->state[stage][0]=sos[stage][1]*input-sos[stage][4]*output+fsr->state[stage][1];
        fsr->state[stage][1]=sos[stage][2]*input-sos[stage][5]*output;
        input=output;
    }
    return input;
}
static void CaptureChannel(UART_HandleTypeDef *uart,uint32_t seq,unsigned channel)
{
    FSR *fsr = &sensors[channel];
    ADC_ChannelConfTypeDef config={0};

    config.Channel=channel==0 ? ADC_CHANNEL_5 : ADC_CHANNEL_9; // PA0 & PA4
    config.Rank=ADC_REGULAR_RANK_1;
    config.SamplingTime=ADC_SAMPLETIME_247CYCLES_5;
    config.SingleDiff=ADC_SINGLE_ENDED;
    config.OffsetNumber=ADC_OFFSET_NONE;
    config.Offset=0;
    HAL_StatusTypeDef configured=adc ? HAL_ADC_ConfigChannel(adc,&config) : HAL_ERROR;

    // Some flags for indicating capturing results.
    uint32_t stamp=HAL_GetTick(), raw=0, peak_stamp=0;
    float filtered=0, guarded=0, peak_value=0;
    unsigned ok=0, movement=0, peak=0;
    // Get raw values
    if(configured==HAL_OK && HAL_ADC_Start(adc)==HAL_OK) {
        if(HAL_ADC_PollForConversion(adc,10)==HAL_OK) {
            raw=HAL_ADC_GetValue(adc);ok=1;
        }
        if(HAL_ADC_Stop(adc)!=HAL_OK)ok=0;
    }

    if(!ok){
        // Not okay, reset the fsr
        fsr->initialized=0;
        resetFSR(fsr);
    }
    else {
        uint32_t interval=stamp - fsr->previous_time;
        if(!fsr->initialized || interval<45U || interval>55U) {
            for(unsigned stage=0; stage<2; stage++){
                for(unsigned j=0; j<2; j++){
                    fsr->state[stage][j]=initial_state[stage][j]*raw;
                }
            }
                
            for(unsigned j=0;j<10;j++){
                fsr->history[j]=(float)raw;
            }
            fsr->history_index=0;
            fsr->safe_value=(float)raw;
            resetFSR(fsr);
            fsr->initialized=1;
        }
        fsr->previous_time=stamp;
        filtered=Filter(fsr, (float)raw);
        movement=fabsf(filtered - fsr->history[fsr->history_index]) > FSR_MOVEMENT_THRESHOLD;
        fsr->history[fsr->history_index]=filtered;
        fsr->history_index=(fsr->history_index+1)%10;

        if(!movement){
            fsr->safe_value=filtered;
        }
        guarded=fsr->safe_value;
        if(movement){
            resetFSR(fsr);
        }
        else {
            if(fsr->have_peak && (uint32_t)(stamp - fsr->last_peak)>=15500U){
                resetFSR(fsr);
            }
            if(fsr->window_count==21) {
                memmove(fsr->window,fsr->window+1,20*sizeof(float));
                memmove(fsr->times,fsr->times+1,20*sizeof(uint32_t));
                fsr->window_count=20;
            }
            fsr->window[fsr->window_count]=guarded;
            fsr->times[fsr->window_count]=stamp;
            fsr->window_count++;
            if(fsr->window_count==21) {
                float center=fsr->window[10];
                float left=fsr->window[0];
                float right=fsr->window[11];
                unsigned maximum=1;
                for(unsigned j=0;j<21;j++) {
                    if(j!=10 && fsr->window[j]>=center)maximum=0;
                    if(j<10 && fsr->window[j]<left)left=fsr->window[j];
                    if(j>10 && fsr->window[j]<right)right=fsr->window[j];
                }
                uint32_t distance=fsr->times[10]-fsr->last_peak;
                if(maximum && center-left>=FSR_MIN_LOCAL_HEIGHT && center-right>=FSR_MIN_LOCAL_HEIGHT &&
                   (!fsr->have_peak || distance>800U)) {
                    peak=1;
                    peak_stamp=fsr->times[10];
                    peak_value=center;
                    if(fsr->have_peak && distance<15000U) {
                        float instant=60000.0f/distance;
                        fsr->bpm=fsr->bpm<0 ? instant : .7f*fsr->bpm+.3f*instant;
                    }
                    fsr->last_peak=peak_stamp;fsr->have_peak=1;
                }
            }
        }
    }
    // Fixed-point fields avoid printf floating-point linker dependencies. 
    char message[192];
    int length=snprintf(message,sizeof(message),
        "%u,%lu,%lu,%lu,%u,%ld,%ld,%u,%u,%ld,%lu,%ld\r\n",
        channel+1,(unsigned long)seq,(unsigned long)stamp,(unsigned long)raw,ok,
        (long)lroundf(filtered*1000),(long)lroundf(guarded*1000),movement,peak,
        fsr->bpm<0 ? -1L : (long)lroundf(fsr->bpm*1000),
        (unsigned long)peak_stamp,(long)lroundf(peak_value*1000));
    if(length>0 && length<(int)sizeof(message))
        HAL_UART_Transmit(uart,(uint8_t*)message,(uint16_t)length,20);
}

void FSR_CaptureAndSend(UART_HandleTypeDef *uart,uint32_t seq)
{
    CaptureChannel(uart,seq,0);
    CaptureChannel(uart,seq,1);
}
