#include <stdint.h>

#include "blackbox.h"
#include "usb_tx.h"
#include <math.h>

// A capture always begins mid-record, because the terminal is attached at an
// arbitrary moment. The decoder hunts for this pattern to find the first boundary,
// so it has to open the record, not close it. 0xA5 cannot appear in ASCII, which is
// what keeps it apart from the once-a-second telemetry line sharing the stream.
#define BLACKBOX_MAGIC 0xA5C3u
#define BLACKBOX_VER   1u

// Wider than the record's 16-bit field on purpose: the telemetry line reports this
// one, and a counter that wrapped every 33 s would be useless to read.
static uint32_t seq;

// packed costs nothing here - the fields are already naturally aligned - but it stops
// a later edit from silently inserting padding. The assert below is what makes the
// layout a contract the compiler checks instead of a comment the decoder must trust.
typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t ver;
    uint8_t flags;
    uint16_t seq;
    uint16_t spare;
    uint32_t ticks;     // loop counter; wall time is ticks * 500 us
    int16_t gx, gy, gz; // raw gyro, sensor LSB: 16.4 per deg/s at +-2000 dps
    int16_t fx, fy, fz; // after the low-pass, same units
    uint16_t m1, m2, m3, m4;
} blackbox_record_t;

_Static_assert(sizeof(blackbox_record_t) == 32, "record layout changed");

void blackbox_log(const uint32_t ticks, const uint8_t flags,
                  const int16_t raw[3], const float filt[3],
                  const uint16_t motors[4]) {
    // Zeroed first: every field is assigned below, but a field added later and
    // forgotten would otherwise ship whatever was on the stack.
    blackbox_record_t log = {};

    log.magic = BLACKBOX_MAGIC;
    log.ver = BLACKBOX_VER;
    log.flags = flags;
    log.seq = seq; // truncated to 16 bits; the decoder only ever compares neighbours
    seq++;
    log.spare = 0;
    log.ticks = ticks;
    log.gx = raw[0];
    log.gy = raw[1];
    log.gz = raw[2];
    // Round, do not truncate: a cast would turn 12.9 into 12 and -12.9 into -12,
    // biasing the two directions differently. lrintf is one FPU instruction here.
    log.fx = (int16_t) lrintf(filt[0]);
    log.fy = (int16_t) lrintf(filt[1]);
    log.fz = (int16_t) lrintf(filt[2]);
    log.m1 = motors[0];
    log.m2 = motors[1];
    log.m3 = motors[2];
    log.m4 = motors[3];

    // usb_tx_write copies, so this local can die on return - and it takes the record
    // whole or not at all, which is why a dropped record never splits one in the file.
    usb_tx_write((const uint8_t *) &log, sizeof log);
}

uint32_t blackbox_seq(void) {
    return seq;
}
