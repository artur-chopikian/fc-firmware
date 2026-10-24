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

// ArduPilot's params on this aircraft: BATT_LOW_VOLT, BATT_CRT_VOLT, BATT_LOW_TIMER.
// The timer is what keeps the sag of a punch, seconds long, from tripping a level.
static const float LOW_V = 21.0f;
static const float CRITICAL_V = 19.8f;
static const uint32_t LEVEL_MS = 10000;
static const float NO_BATTERY_V = 5.0f; // on USB alone the sense pin reads ~0

static float raw_v;
static float filtered_v;
static uint8_t started;
static uint8_t seeded;
static enum battery_level level;
static uint32_t above_low_ms;      // when the voltage was last at or over LOW_V
static uint32_t above_critical_ms; // ... and over CRITICAL_V

void battery_init(void) {
    // The ADC measures its own zero offset and subtracts it from then on; uncalibrated, an
    // H7 ADC reads noticeably off.
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
}

static void update_level(void) {
    const uint32_t now = HAL_GetTick();
    if (filtered_v < NO_BATTERY_V) {
        level = BATTERY_NONE; // unplugged: the next pack starts fresh
        above_low_ms = above_critical_ms = now;
        return;
    }
    if (filtered_v >= LOW_V) {
        above_low_ms = now;
    }
    if (filtered_v >= CRITICAL_V) {
        above_critical_ms = now;
    }
    if (now - above_critical_ms >= LEVEL_MS) {
        level = BATTERY_CRITICAL;
    } else if (now - above_low_ms >= LEVEL_MS && level < BATTERY_LOW) {
        level = BATTERY_LOW;
    } else if (level == BATTERY_NONE) {
        level = BATTERY_OK;
    }
}

void battery_update(void) {
    if (started && __HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_EOC)) {
        raw_v = (float) HAL_ADC_GetValue(&hadc1) / FULL_SCALE * VREF * DIVIDER; // clears EOC
        // Seeded from the first reading, or the filter would climb from 0 V for seconds
        filtered_v = seeded ? filtered_v + ALPHA * (raw_v - filtered_v) : raw_v;
        seeded = 1;
        started = 0;
        update_level();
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

enum battery_level battery_level(void) {
    return level;
}
