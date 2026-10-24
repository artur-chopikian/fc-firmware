#ifndef BLACKBOX_H
#define BLACKBOX_H

#include <stdint.h>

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

// One cycle as the loop saw it, in plain units; blackbox.c only scales and packs it.
// Axes are roll, pitch, yaw.
struct blackbox_frame {
    uint32_t ticks;
    uint8_t flags;          // BLACKBOX_FLAG_*
    int16_t raw[3];         // gyro, sensor LSB
    float filt[3];          // gyro after the low-pass, sensor LSB
    uint16_t motors[4];     // us, as the timers got them
    float setpoint[3];      // deg/s
    float p[3], i[3], d[3]; // PID terms, on the mixer's scale
    float throttle;         // 0..1
    float roll, pitch;      // deg
    float vbat;             // battery, V
};

void blackbox_log(const struct blackbox_frame *f);

uint32_t blackbox_seq(void);

// Whether `p` is the start of a record: the SD log asks this of a file's first bytes.
int blackbox_is_record(const uint8_t *p);

#endif
