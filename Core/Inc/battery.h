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

#endif
