
#include "air_pressure_sensor.h"
#include "main.h"

#include <limits.h>

// ============================================================
// Configuration
// ============================================================

#define APS_READ_TIMEOUT_MS 500U
#define APS_ZERO_SAMPLES    8U

// ADC counts per kPa.
// TODO: Replace with calibrated values for each sensor.
// A negative value is valid if pressure increases while
// raw ADC readings decrease.
// Zero means the conversion coefficient is not calibrated.
#define APS_0_COUNTS_PER_KPA  0.0f
#define APS_1_COUNTS_PER_KPA  0.0f
#define APS_2_COUNTS_PER_KPA  0.0f

// ============================================================
// GPIO Configuration
// ============================================================

// Assign these GPIO names in STM32CubeMX.
// Pin numbers are intentionally left unspecified.

typedef struct {
    GPIO_TypeDef *dout_port;
    uint16_t dout_pin;

    GPIO_TypeDef *sck_port;
    uint16_t sck_pin;

    int32_t offset;
    bool zeroed;
    float counts_per_kpa;
} AirPressureSensor;

static AirPressureSensor sensors[NUM_AIR_PRESSURE_SENSORS] = {
    {
        .dout_port = APS_0_DOUT_GPIO_Port,
        .dout_pin  = APS_0_DOUT_Pin,
        .sck_port  = APS_0_SCK_GPIO_Port,
        .sck_pin   = APS_0_SCK_Pin,
        .counts_per_kpa = APS_0_COUNTS_PER_KPA
    },
    {
        .dout_port = APS_1_DOUT_GPIO_Port,
        .dout_pin  = APS_1_DOUT_Pin,
        .sck_port  = APS_1_SCK_GPIO_Port,
        .sck_pin   = APS_1_SCK_Pin,
        .counts_per_kpa = APS_1_COUNTS_PER_KPA
    },
    {
        .dout_port = APS_2_DOUT_GPIO_Port,
        .dout_pin  = APS_2_DOUT_Pin,
        .sck_port  = APS_2_SCK_GPIO_Port,
        .sck_pin   = APS_2_SCK_Pin,
        .counts_per_kpa = APS_2_COUNTS_PER_KPA
    }
};

// ============================================================
// Private Helper Functions
// ============================================================

static bool valid_sensor(int num)
{
    return num >= 0 && num < NUM_AIR_PRESSURE_SENSORS;
}

// Microsecond delay using the Cortex-M4 cycle counter.
// Requires DWT to have been enabled during init().
static void delay_us(uint32_t us)
{
    uint32_t cycles = (SystemCoreClock / 1000000U) * us;
    uint32_t start = DWT->CYCCNT;

    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
    }
}

static bool HX710B_is_ready(int num)
{
    if (!valid_sensor(num)) {
        return false;
    }

    AirPressureSensor *s = &sensors[num];

    return HAL_GPIO_ReadPin(s->dout_port, s->dout_pin)
           == GPIO_PIN_RESET;
}

static bool wait_ready(int num)
{
    uint32_t start = HAL_GetTick();

    while (!pressure_is_ready(num)) {
        if ((HAL_GetTick() - start) >=
            APS_READ_TIMEOUT_MS) {
            return false;
        }
    }

    return true;
}

// ============================================================
// Raw ADC Reading
// ============================================================

static bool read_raw_internal(int num, int32_t *result)
{
    if (!valid_sensor(num) || result == NULL) {
        return false;
    }

    if (!wait_ready(num)) {
        return false;
    }

    AirPressureSensor *s = &sensors[num];
    uint32_t value = 0;

    // Prevent an interrupt from stretching SCK high
    // beyond the HX710B power-down threshold.
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    // Read 24 bits, MSB first.
    for (int i = 0; i < 24; i++) {
        HAL_GPIO_WritePin(
            s->sck_port, s->sck_pin, GPIO_PIN_SET
        );

        delay_us(1);

        value <<= 1;

        if (HAL_GPIO_ReadPin(s->dout_port, s->dout_pin)
            == GPIO_PIN_SET) {
            value |= 1U;
        }

        HAL_GPIO_WritePin(
            s->sck_port, s->sck_pin, GPIO_PIN_RESET
        );

        delay_us(1);
    }

    // 25th pulse selects differential input, 10 SPS.
    HAL_GPIO_WritePin(
        s->sck_port, s->sck_pin, GPIO_PIN_SET
    );

    delay_us(1);

    HAL_GPIO_WritePin(
        s->sck_port, s->sck_pin, GPIO_PIN_RESET
    );

    delay_us(1);

    __set_PRIMASK(primask);

    // Sign extend signed 24-bit ADC data to int32_t.
    if (value & 0x800000UL) {
        value |= 0xFF000000UL;
    }

    // Explicitly convert 24-bit two's-complement data.
    int64_t signed_value = (int64_t)value;
    if (signed_value >= 0x80000000LL) {
        signed_value -= 0x100000000LL;
    }

    *result = (int32_t)signed_value;
    return true;
}

// ============================================================
// Public Interface Implementations
// ============================================================

static bool HX710B_init(void)
{
    // Enable the Cortex-M4 cycle counter for delays.
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
        return false;
    }

    for (int i = 0; i < NUM_AIR_PRESSURE_SENSORS; i++) {
        sensors[i].offset = 0;
        sensors[i].zeroed = false;

        // SCK must remain LOW during normal operation.
        HAL_GPIO_WritePin(
            sensors[i].sck_port,
            sensors[i].sck_pin,
            GPIO_PIN_RESET
        );
    }

    // GPIO and power must already be initialized.
    // First ADC conversion will take some time.
    return true;
}

static int32_t HX710B_read_raw(int num)
{
    int32_t raw;

    if (!read_raw_internal(num, &raw)) {
        return INT32_MIN;
    }

    return raw;
}

static bool HX710B_read(int num, float *pressure_kpa)
{
    if (!valid_sensor(num) || pressure_kpa == NULL) {
        return false;
    }

    AirPressureSensor *s = &sensors[num];

    if (!s->zeroed || s->counts_per_kpa == 0.0f) {
        return false;
    }

    int32_t raw;

    if (!read_raw_internal(num, &raw)) {
        return false;
    }

    *pressure_kpa =
        ((float)raw - (float)s->offset) /
        s->counts_per_kpa;

    return true;
}

static bool HX710B_read_all(
    float pressure_kpa[NUM_AIR_PRESSURE_SENSORS]
)
{
    if (pressure_kpa == NULL) {
        return false;
    }

    float values[NUM_AIR_PRESSURE_SENSORS];

    for (int i = 0; i < NUM_AIR_PRESSURE_SENSORS; i++) {
        if (!pressure_read(i, &values[i])) {
            return false;
        }
    }

    for (int i = 0; i < NUM_AIR_PRESSURE_SENSORS; i++) {
        pressure_kpa[i] = values[i];
    }

    return true;
}

static bool HX710B_zero(int num)
{
    if (!valid_sensor(num)) {
        return false;
    }

    int64_t sum = 0;

    // Average several ADC samples to reduce noise.
    for (int i = 0; i < APS_ZERO_SAMPLES; i++) {
        int32_t raw;

        if (!read_raw_internal(num, &raw)) {
            return false;
        }

        sum += raw;
    }

    sensors[num].offset =
        (int32_t)(sum / APS_ZERO_SAMPLES);

    sensors[num].zeroed = true;

    return true;
}

// ============================================================
// Global Interface Instance
// ============================================================

const AirPressureSensorInterface air_pressure_sensor = {
    .init     = HX710B_init,
    .read     = HX710B_read,
    .read_all = HX710B_read_all,
    .read_raw = HX710B_read_raw,
    .is_ready = HX710B_is_ready,
    .zero     = HX710B_zero
};
