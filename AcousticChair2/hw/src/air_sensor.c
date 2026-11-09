#include "air_sensor.h"

static inline void delay_us(uint32_t us) {
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    while ((DWT->CYCCNT - start) < ticks);
}

static void DWT_Init(void) {
    if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk)) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    }
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void AirSensor_Init(void) {
    DWT_Init();
    HAL_GPIO_WritePin(HX710_CLK_GPIO_Port, HX710_CLK_Pin, GPIO_PIN_RESET);
    InflateValve_Close(); // Ensure valve is closed at startup
    DeflateValve_Close();
}

void InflateValve_Open(void) {
    HAL_GPIO_WritePin(VALVE_CTRL_GPIO_Port, VALVE_CTRL_Pin, GPIO_PIN_SET);
}

void InflateValve_Close(void) {
    HAL_GPIO_WritePin(VALVE_CTRL_GPIO_Port, VALVE_CTRL_Pin, GPIO_PIN_RESET);
}

void DeflateValve_Open(void){
    HAL_GPIO_WritePin(DEFLATE_VALVE_CTRL_GPIO_Port, DEFLATE_VALVE_CTRL_Pin, GPIO_PIN_SET);
}

void DeflateValve_Close(void) {
    HAL_GPIO_WritePin(DEFLATE_VALVE_CTRL_GPIO_Port, DEFLATE_VALVE_CTRL_Pin, GPIO_PIN_RESET);
}

bool AirSensor_ReadRaw(int32_t *result) {
    uint32_t startTime = HAL_GetTick();

    while (HAL_GPIO_ReadPin(HX710_DATA_GPIO_Port, HX710_DATA_Pin) == GPIO_PIN_SET) {
        if ((HAL_GetTick() - startTime) > 1000) {
            return false;
        }
    }

    uint32_t value = 0;

    for (int i = 0; i < 24; i++) {
        HAL_GPIO_WritePin(HX710_CLK_GPIO_Port, HX710_CLK_Pin, GPIO_PIN_SET);
        delay_us(1);

        value = (value << 1) | (HAL_GPIO_ReadPin(HX710_DATA_GPIO_Port, HX710_DATA_Pin) == GPIO_PIN_SET ? 1 : 0);

        HAL_GPIO_WritePin(HX710_CLK_GPIO_Port, HX710_CLK_Pin, GPIO_PIN_RESET);
        delay_us(1);
    }

    HAL_GPIO_WritePin(HX710_CLK_GPIO_Port, HX710_CLK_Pin, GPIO_PIN_SET);
    delay_us(1);
    HAL_GPIO_WritePin(HX710_CLK_GPIO_Port, HX710_CLK_Pin, GPIO_PIN_RESET);
    delay_us(1);

    if (value & 0x800000) {
        value |= 0xFF000000;
    }

    *result = (int32_t)value;
    return true;
}

bool AirSensor_Process(AirSensorData_t *data) {
    if (!data) return false;

    if (AirSensor_ReadRaw(&data->raw_adc)) {
        int32_t deltaADC = data->raw_adc - HX710_ATM_RAW;
        data->gauge_pressure_pa = (float)deltaADC / HX710_COUNTS_PER_PA;
        data->gauge_pressure_kpa = data->gauge_pressure_pa / 1000.0f;
        data->absolute_pressure_pa = HX710_ATM_PRESSURE_PA + data->gauge_pressure_pa;
        return true;
    }

    return false;
}

/* Continuous inflation and pulse/settle deflation controller. */
#include <stdio.h>
#include <math.h>

static bool control_inflating;
static bool control_recovering;

static void CloseBoth(void)
{
    InflateValve_Close();
    DeflateValve_Close();
}

static void LogPressure(float p, const char *state)
{
    int32_t milli = (int32_t)(p * 1000.0f);
    uint32_t mag = (uint32_t)(milli < 0 ? -milli : milli);
    printf("[%s] %s%lu.%03lu kPa\r\n", state, milli < 0 ? "-" : "",
           (unsigned long)(mag / 1000U), (unsigned long)(mag % 1000U));
}

static bool ReadSettled(float *pressure)
{
    CloseBoth();
    HAL_Delay(PRESSURE_SETTLE_MS);
    AirSensorData_t data;
    /* Discard a conversion that may have started during airflow. */
    if (!AirSensor_Process(&data)) return false;
    float sum = 0.0f, low = 0.0f, high = 0.0f;
    for (uint32_t i = 0; i < PRESSURE_WINDOW_SAMPLES; ++i) {
        HAL_Delay(100U);
        if (!AirSensor_Process(&data) || !isfinite(data.gauge_pressure_kpa)) return false;
        float p = data.gauge_pressure_kpa;
        if (i == 0) low = high = p;
        if (p < low) low = p;
        if (p > high) high = p;
        sum += p;
    }
    if (high - low > PRESSURE_STABLE_RANGE_KPA) return false;
    *pressure = sum / PRESSURE_WINDOW_SAMPLES;
    return true;
}

void AirControl_Init(void)
{
    CloseBoth();
    control_inflating = true;
    control_recovering = false;
    printf("Air control: continuous inflate / pulse deflate; 0.83 to 1.0 kPa, threshold hold enabled\r\n");
}


/* Return 1 when confirmed, 0 on a threshold violation, -1 on read failure.
 * The caller has already obtained the first qualifying measurement.
 * This verifies sampled persistence, not pressure between samples. */
static int ConfirmThreshold(bool high, float *pressure)
{
    uint32_t start = HAL_GetTick();
    uint32_t duration = high ? HIGH_PRESSURE_HOLD_MS : LOW_PRESSURE_HOLD_MS;
    do {
        HAL_Delay(HOLD_SAMPLE_MS);
        AirSensorData_t data;
        if (!AirSensor_Process(&data) || !isfinite(data.gauge_pressure_kpa)) return -1;
        *pressure = data.gauge_pressure_kpa;
        if (high ? *pressure < TARGET_PRESSURE_KPA : *pressure > REINFLATE_PRESSURE_KPA) return 0;
    } while ((uint32_t)(HAL_GetTick() - start) < duration);
    return 1;
}

static void SensorFault(void)
{
    CloseBoth();
    control_recovering = true;
    printf("[FAULT] Both valves closed; retrying measurement.\r\n");
}

void AirControl_Update(void)
{
    float pressure;
    if (control_recovering || !control_inflating) {
        if (!ReadSettled(&pressure)) {
            printf("[HOLD] Both closed; pressure not ready.\r\n");
            return;
        }
        control_recovering = false;
        LogPressure(pressure, "SETTLED");
        if (pressure <= REINFLATE_PRESSURE_KPA) {
            /* Keep both closed while confirming the low threshold. */
            int result = ConfirmThreshold(false, &pressure);
            if (result < 0) { SensorFault(); return; }
            if (result == 0) return;
            control_inflating = true;
            LogPressure(pressure, "LOW CONFIRMED / INFLATE");
        }
        if (!control_inflating) {
            InflateValve_Close();
            DeflateValve_Open();
            HAL_Delay(DEFLATE_PULSE_MS);
            DeflateValve_Close();
            return;
        }
    }

    AirSensorData_t data;
    if (!AirSensor_Process(&data) || !isfinite(data.gauge_pressure_kpa)) {
        SensorFault();
        return;
    }
    pressure = data.gauge_pressure_kpa;
    if (pressure >= TARGET_PRESSURE_KPA) {
        /* Preserve continuous inflation during high-threshold confirmation. */
        int result = ConfirmThreshold(true, &pressure);
        if (result < 0) { SensorFault(); return; }
        if (result == 1) {
            CloseBoth();
            control_inflating = false;
            LogPressure(pressure, "HIGH CONFIRMED / DEFLATE MODE");
            return;
        }
    }
    DeflateValve_Close();
    InflateValve_Open();
    LogPressure(pressure, "INFLATE OPEN");
    HAL_Delay(100U);
}
