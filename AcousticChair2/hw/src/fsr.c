#include "fsr.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
static const float sos[2][6] = {
    {4.3726887978200715e-06f, 8.7453775956401429e-06f, 4.3726887978200715e-06f, 1.0000000000000000e+00f, -1.8318538630923638e+00f, 8.4001993670248787e-01f},
    {1.0000000000000000e+00f, 2.0000000000000000e+00f, 1.0000000000000000e+00f, 1.0000000000000000e+00f, -1.9219088935788229e+00f, 9.3047641624704647e-01f}
};
static const float initial_state[2][2] = {
    {2.1375079782580885e-03f, -1.7948497735667667e-03f},
    {9.9785811933295021e-01f, -9.2833453557999612e-01f}
};

static ADC_HandleTypeDef *adc;
static float state[2][2], history[10], window[21];
static uint32_t times[21];
static uint32_t previous_time, last_peak;
static unsigned history_index, window_count;
static float safe_value, bpm;
static uint8_t initialized, have_peak;

static void ResetDetector(void)
{
    window_count=0;
    have_peak=0;
    bpm=-1.0f;
}
void FSR_Init(ADC_HandleTypeDef *hadc)
{
    adc=hadc;
    initialized=0;
    ResetDetector();
}
static float Filter(float input)
{
    for(unsigned stage=0;stage<2;stage++) {
        float output=sos[stage][0]*input+state[stage][0];
        state[stage][0]=sos[stage][1]*input-sos[stage][4]*output+state[stage][1];
        state[stage][1]=sos[stage][2]*input-sos[stage][5]*output;
        input=output;
    }
    return input;
}
void FSR_CaptureAndSend(UART_HandleTypeDef *uart,uint32_t seq)
{
    uint32_t stamp=HAL_GetTick(), raw=0, peak_stamp=0;
    float filtered=0, guarded=0, peak_value=0;
    unsigned ok=0, movement=0, peak=0;
    if(adc && HAL_ADC_Start(adc)==HAL_OK) {
        if(HAL_ADC_PollForConversion(adc,10)==HAL_OK) {
            raw=HAL_ADC_GetValue(adc);ok=1;
        }
        if(HAL_ADC_Stop(adc)!=HAL_OK)ok=0;
    }
    if(!ok) {initialized=0;ResetDetector();}
    else {
        uint32_t interval=stamp-previous_time;
        if(!initialized || interval<45U || interval>55U) {
            for(unsigned stage=0;stage<2;stage++)
                for(unsigned j=0;j<2;j++)state[stage][j]=initial_state[stage][j]*raw;
            for(unsigned j=0;j<10;j++)history[j]=(float)raw;
            history_index=0;safe_value=(float)raw;
            ResetDetector();initialized=1;
        }
        previous_time=stamp;
        filtered=Filter((float)raw);
        movement=fabsf(filtered-history[history_index])>FSR_MOVEMENT_THRESHOLD;
        history[history_index]=filtered;
        history_index=(history_index+1)%10;
        if(!movement)safe_value=filtered;
        guarded=safe_value;
        if(movement)ResetDetector();
        else {
            if(have_peak && (uint32_t)(stamp-last_peak)>=15500U)ResetDetector();
            if(window_count==21) {
                memmove(window,window+1,20*sizeof(float));
                memmove(times,times+1,20*sizeof(uint32_t));
                window_count=20;
            }
            window[window_count]=guarded;times[window_count]=stamp;window_count++;
            if(window_count==21) {
                float center=window[10], left=window[0],right=window[11];
                unsigned maximum=1;
                for(unsigned j=0;j<21;j++) {
                    if(j!=10 && window[j]>=center)maximum=0;
                    if(j<10 && window[j]<left)left=window[j];
                    if(j>10 && window[j]<right)right=window[j];
                }
                uint32_t distance=times[10]-last_peak;
                if(maximum && center-left>=FSR_MIN_LOCAL_HEIGHT && center-right>=FSR_MIN_LOCAL_HEIGHT &&
                   (!have_peak || distance>800U)) {
                    peak=1;peak_stamp=times[10];peak_value=center;
                    if(have_peak && distance<15000U) {
                        float instant=60000.0f/distance;
                        bpm=bpm<0 ? instant : .7f*bpm+.3f*instant;
                    }
                    last_peak=peak_stamp;have_peak=1;
                }
            }
        }
    }
    /* Fixed-point fields avoid printf floating-point linker dependencies. */
    char message[192];
    int length=snprintf(message,sizeof(message),
        "%lu,%lu,%lu,%u,%ld,%ld,%u,%u,%ld,%lu,%ld\r\n",
        (unsigned long)seq,(unsigned long)stamp,(unsigned long)raw,ok,
        (long)lroundf(filtered*1000),(long)lroundf(guarded*1000),movement,peak,
        bpm<0 ? -1L : (long)lroundf(bpm*1000),
        (unsigned long)peak_stamp,(long)lroundf(peak_value*1000));
    if(length>0 && length<(int)sizeof(message))
        HAL_UART_Transmit(uart,(uint8_t*)message,(uint16_t)length,20);
}
