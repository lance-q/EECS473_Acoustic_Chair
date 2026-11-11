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
typedef struct {
float state[2][2], history[10], window[21];
uint32_t times[21];
uint32_t previous_time, last_peak;
unsigned history_index, window_count;
float safe_value, bpm;
uint8_t initialized, have_peak;

} FSR_State;
static FSR_State sensors[2];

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
static void CaptureChannel(UART_HandleTypeDef *uart,uint32_t seq,unsigned channel)
{
    FSR_State *detector=&sensors[channel];
    ADC_ChannelConfTypeDef config={0};
    config.Channel=channel==0 ? ADC_CHANNEL_5 : ADC_CHANNEL_6;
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
        if(!detector->initialized || interval<45U || interval>55U) {
            for(unsigned stage=0;stage<2;stage++)
                for(unsigned j=0;j<2;j++)detector->state[stage][j]=initial_state[stage][j]*raw;
            for(unsigned j=0;j<10;j++)detector->history[j]=(float)raw;
            detector->history_index=0;detector->safe_value=(float)raw;
            ResetDetector(detector);detector->initialized=1;
        }
        detector->previous_time=stamp;
        filtered=Filter(detector,(float)raw);
        movement=fabsf(filtered-detector->history[detector->history_index])>FSR_MOVEMENT_THRESHOLD;
        detector->history[detector->history_index]=filtered;
        detector->history_index=(detector->history_index+1)%10;
        if(!movement)detector->safe_value=filtered;
        guarded=detector->safe_value;
        if(movement)ResetDetector(detector);
        else {
            if(detector->have_peak && (uint32_t)(stamp-detector->last_peak)>=15500U)ResetDetector(detector);
            if(detector->window_count==21) {
                memmove(detector->window,detector->window+1,20*sizeof(float));
                memmove(detector->times,detector->times+1,20*sizeof(uint32_t));
                detector->window_count=20;
            }
            detector->window[detector->window_count]=guarded;detector->times[detector->window_count]=stamp;detector->window_count++;
            if(detector->window_count==21) {
                float center=detector->window[10], left=detector->window[0],right=detector->window[11];
                unsigned maximum=1;
                for(unsigned j=0;j<21;j++) {
                    if(j!=10 && detector->window[j]>=center)maximum=0;
                    if(j<10 && detector->window[j]<left)left=detector->window[j];
                    if(j>10 && detector->window[j]<right)right=detector->window[j];
                }
                uint32_t distance=detector->times[10]-detector->last_peak;
                if(maximum && center-left>=FSR_MIN_LOCAL_HEIGHT && center-right>=FSR_MIN_LOCAL_HEIGHT &&
                   (!detector->have_peak || distance>800U)) {
                    peak=1;peak_stamp=detector->times[10];peak_value=center;
                    if(detector->have_peak && distance<15000U) {
                        float instant=60000.0f/distance;
                        detector->bpm=detector->bpm<0 ? instant : .7f*detector->bpm+.3f*instant;
                    }
                    detector->last_peak=peak_stamp;detector->have_peak=1;
                }
            }
        }
    }
    /* Fixed-point fields avoid printf floating-point linker dependencies. */
    char message[192];
    int length=snprintf(message,sizeof(message),
        "%u,%lu,%lu,%lu,%u,%ld,%ld,%u,%u,%ld,%lu,%ld\r\n",
        channel+1,(unsigned long)seq,(unsigned long)stamp,(unsigned long)raw,ok,
        (long)lroundf(filtered*1000),(long)lroundf(guarded*1000),movement,peak,
        detector->bpm<0 ? -1L : (long)lroundf(detector->bpm*1000),
        (unsigned long)peak_stamp,(long)lroundf(peak_value*1000));
    if(length>0 && length<(int)sizeof(message))
        HAL_UART_Transmit(uart,(uint8_t*)message,(uint16_t)length,20);
}

void FSR_CaptureAndSend(UART_HandleTypeDef *uart,uint32_t seq)
{
    CaptureChannel(uart,seq,0);
    CaptureChannel(uart,seq,1);
}
