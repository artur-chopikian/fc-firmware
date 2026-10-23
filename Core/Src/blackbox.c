#include <stdint.h>

#include "blackbox.h"
#include "usb_tx.h"
#include <math.h>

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
    uint16_t spare2;
} blackbox_record_t;

_Static_assert(sizeof(blackbox_record_t) == 64, "record layout changed");

// Rounded and clamped: a float past the int16 range converts to an undefined value,
// and a P term at full gyro scale can reach it. A pinned 32767 in the log is readable.
static int16_t to_i16(const float v) {
    if (v >= 32767.0f) {
        return 32767;
    }
    if (v <= -32768.0f) {
        return -32768;
    }
    return (int16_t) lrintf(v);
}

void blackbox_log(const uint32_t ticks, const uint8_t flags,
                  const int16_t raw[3], const float filt[3],
                  const uint16_t motors[4],
                  const float setpoint[3], const struct pid *const pids[3],
                  const float throttle, const struct attitude *att) {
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
    for (int k = 0; k < 3; k++) {
        log.sp[k] = to_i16(setpoint[k] * 10.0f);
        log.p[k] = to_i16(pids[k]->p_term * 10000.0f);
        log.i[k] = to_i16(pids[k]->integral * 10000.0f);
        log.d[k] = to_i16(pids[k]->d_term * 10000.0f);
    }
    log.thr = to_i16(throttle * 10000.0f);
    log.roll = to_i16(att->roll * 5729.578f);  // rad to deg x 100
    log.pitch = to_i16(att->pitch * 5729.578f);
    log.spare2 = 0;

    // usb_tx_write copies, so this local can die on return - and it takes the record
    // whole or not at all, which is why a dropped record never splits one in the file.
    usb_tx_write((const uint8_t *) &log, sizeof log);
}

uint32_t blackbox_seq(void) {
    return seq;
}
