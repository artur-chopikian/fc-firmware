#ifndef BATTERY_H
#define BATTERY_H

// Battery voltage from ADC1 on PC0, behind the board's 1:11 divider.
//
// battery_update() runs once per loop cycle and never waits: it collects the conversion
// started the cycle before - done long since, ~13 us against 500 - and starts the next.

// Offset calibration; blocks for a few ms, so at boot.
void battery_init(void);

// Once per loop cycle.
void battery_update(void);

// Volts, low-passed at ~1 Hz: the trend, not the sag of a single punch.
float battery_volts(void);

// Volts, the latest conversion unfiltered: the sag under a punch is in here.
float battery_volts_raw(void);

enum battery_level {
    BATTERY_NONE,     // no battery: the board runs on USB alone
    BATTERY_OK,
    BATTERY_LOW,      // under BATT_LOW_VOLT for BATT_LOW_TIMER
    BATTERY_CRITICAL, // under BATT_CRT_VOLT for BATT_LOW_TIMER
};

// Low and critical hold until the battery is unplugged: a resting pack climbs back over
// the threshold, and the warning must not go out with it.
enum battery_level battery_level(void);

#endif
