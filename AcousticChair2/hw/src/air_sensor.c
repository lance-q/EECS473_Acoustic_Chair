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