#include "battery.h"

#include "main.h"
#include "adc.h"

// The board's 1:11 divider (hwdef.dat HAL_BATT_VOLT_SCALE, BATT_VOLT_MULT 11), trimmed to
// a multimeter: 11 read 23.08 V where it showed 22.99 V, 2026-10-24. One point, one meter.
static const float DIVIDER = 10.957f;
static const float VREF = 3.3f;
static const float FULL_SCALE = 65535.0f; // 16-bit
// 1 - exp(-2 pi * 1 Hz * 500 us): a first-order low-pass at ~1 Hz, run at 2 kHz
static const float ALPHA = 0.00314f;

static float raw_v;
static float filtered_v;
static uint8_t started;
static uint8_t seeded;

void battery_init(void) {
    // The ADC measures its own zero offset and subtracts it from then on; uncalibrated, an
    // H7 ADC reads noticeably off.
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
}

void battery_update(void) {
    if (started && __HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_EOC)) {
        raw_v = (float) HAL_ADC_GetValue(&hadc1) / FULL_SCALE * VREF * DIVIDER; // clears EOC
        // Seeded from the first reading, or the filter would climb from 0 V for seconds
        filtered_v = seeded ? filtered_v + ALPHA * (raw_v - filtered_v) : raw_v;
        seeded = 1;
        started = 0;
    }
    if (!started) {
        started = HAL_ADC_Start(&hadc1) == HAL_OK;
    }
}

float battery_volts(void) {
    return filtered_v;
}

float battery_volts_raw(void) {
    return raw_v;
}
