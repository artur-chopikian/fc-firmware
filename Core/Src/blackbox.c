#include <stdint.h>

#include "blackbox.h"
#include "usb_tx.h"
#include "sdlog.h"

// A capture always begins mid-record, because the terminal is attached at an
// arbitrary moment. The decoder hunts for this pattern to find the first boundary,
// so it has to open the record, not close it. 0xA5 cannot appear in ASCII, which is
// what keeps it apart from the once-a-second telemetry line sharing the stream.
#define BLACKBOX_MAGIC 0xA5C3u
#define BLACKBOX_VER   2u // 2: setpoint, P/I/D, throttle and attitude added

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
    int16_t sp[3];      // setpoint, deg/s x 10
    int16_t p[3];       // PID terms on the mixer's scale, x 10000
    int16_t i[3];
    int16_t d[3];
    int16_t thr;        // throttle 0..1, x 10000
    int16_t roll, pitch; // attitude, deg x 100
    int16_t vbat;       // battery, V x 100; was a zero spare, so older v2 logs read 0
} blackbox_record_t;

_Static_assert(sizeof(blackbox_record_t) == 64, "record layout changed");

// Clamped: a float past the int16 range converts to an undefined value, and a P term at
// full gyro scale can reach it. A pinned 32767 in the log is readable.
// Rounded, not truncated: a bare cast turns 12.9 into 12 and -12.9 into -12, biasing the
// two directions differently. Not lrintf: here it is a ~30-instruction library call.
static int16_t to_i16(const float v) {
    if (v >= 32767.0f) {
        return 32767;
    }
    if (v <= -32768.0f) {
        return -32768;
    }
    return (int16_t) (v >= 0.0f ? v + 0.5f : v - 0.5f);
}

void blackbox_log(const struct blackbox_frame *f) {
    // Zeroed first: every field is assigned below, but a field added later and
    // forgotten would otherwise ship whatever was on the stack.
    blackbox_record_t log = {};

    log.magic = BLACKBOX_MAGIC;
    log.ver = BLACKBOX_VER;
    log.flags = f->flags;
    log.seq = seq; // truncated to 16 bits; the decoder only ever compares neighbours
    seq++;
    log.spare = 0;
    log.ticks = f->ticks;
    log.gx = f->raw[0];
    log.gy = f->raw[1];
    log.gz = f->raw[2];
    log.fx = to_i16(f->filt[0]);
    log.fy = to_i16(f->filt[1]);
    log.fz = to_i16(f->filt[2]);
    log.m1 = f->motors[0];
    log.m2 = f->motors[1];
    log.m3 = f->motors[2];
    log.m4 = f->motors[3];
    for (int k = 0; k < 3; k++) {
        log.sp[k] = to_i16(f->setpoint[k] * 10.0f);
        log.p[k] = to_i16(f->p[k] * 10000.0f);
        log.i[k] = to_i16(f->i[k] * 10000.0f);
        log.d[k] = to_i16(f->d[k] * 10000.0f);
    }
    log.thr = to_i16(f->throttle * 10000.0f);
    log.roll = to_i16(f->roll * 100.0f);
    log.pitch = to_i16(f->pitch * 100.0f);
    log.vbat = to_i16(f->vbat * 100.0f);

    // Both copy, so this local can die on return - and both take the record whole or not
    // at all, which is why a dropped record never splits one in the file.
    usb_tx_write((const uint8_t *) &log, sizeof log);
    sdlog_write(&log, sizeof log);
}

int blackbox_is_record(const uint8_t *p) {
    return (p[0] | (p[1] << 8)) == BLACKBOX_MAGIC; // little-endian, as the record is written
}

uint32_t blackbox_seq(void) {
    return seq;
}
