#ifndef BLACKBOX_H
#define BLACKBOX_H

#include <stdint.h>

#include "attitude.h"
#include "pid.h"

// One 64-byte binary record per control cycle, out over usb_tx: 2 kHz, 128 kB/s.
// Text is not an option in a 500 us budget - snprintf alone would eat it. Numbers
// go out in the sensor's own units and tools/blackbox_decode.py converts them.
//
// Nothing is stored on the board. This is a stream; the file exists only where the
// capture put it. Free flight will need the SD card instead.

// Bits of the record's `flags` byte. Shared with the decoder - change one, change both.
#define BLACKBOX_FLAG_ARMED (1u << 0)
#define BLACKBOX_FLAG_LINK  (1u << 1)
#define BLACKBOX_FLAG_ANGLE (1u << 2)

// setpoint in deg/s and pids[] in roll, pitch, yaw order, as the loop just used them.
void blackbox_log(uint32_t ticks, uint8_t flags,
                  const int16_t raw[3], const float filt[3],
                  const uint16_t motors[4],
                  const float setpoint[3], const struct pid *const pids[3],
                  float throttle, const struct attitude *att);

uint32_t blackbox_seq(void);

#endif
