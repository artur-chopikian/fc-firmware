#ifndef MOTORS_H
#define MOTORS_H

#include <stdint.h>

void motors_set(uint16_t m1_us, uint16_t m2_us, uint16_t m3_us, uint16_t m4_us);

void motors_stop(void);

// Fills out[4] with the values last applied, after clamping. C cannot return an
// array, so the caller provides the room.
void motors_get(uint16_t out[4]);

#endif
