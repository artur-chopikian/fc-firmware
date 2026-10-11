#include <stdint.h>

#include "blackbox.h"
#include "usb_tx.h"
#include <math.h>

#define BLACKBOX_MAGIC 0xA5C3u
#define BLACKBOX_VER   1u

static uint32_t seq;

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t ver;
    uint8_t flags;
    uint16_t seq;
    uint16_t spare;
    uint32_t ticks;
    int16_t gx, gy, gz;
    int16_t fx, fy, fz;
    uint16_t m1, m2, m3, m4;
} blackbox_record_t;

_Static_assert(sizeof(blackbox_record_t) == 32, "record layout changed");

void blackbox_log(const uint32_t ticks, const uint8_t flags,
                  const int16_t raw[3], const float filt[3],
                  const uint16_t motors[4]) {
    blackbox_record_t log = {};

    log.magic = BLACKBOX_MAGIC;
    log.ver = BLACKBOX_VER;
    log.flags = flags;
    log.seq = seq;
    seq++;
    log.spare = 0;
    log.ticks = ticks;
    log.gx = raw[0];
    log.gy = raw[1];
    log.gz = raw[2];
    log.fx = (int16_t) lrintf(filt[0]);
    log.fy = (int16_t) lrintf(filt[1]);
    log.fz = (int16_t) lrintf(filt[2]);
    log.m1 = motors[0];
    log.m2 = motors[1];
    log.m3 = motors[2];
    log.m4 = motors[3];

    usb_tx_write((const uint8_t *) &log, sizeof log);
}

uint32_t blackbox_seq(void) {
    return seq;
}
