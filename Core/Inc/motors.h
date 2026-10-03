#ifndef MOTORS_H
#define MOTORS_H

#include <stdint.h>

void motors_set(uint16_t m1_us, uint16_t m2_us, uint16_t m3_us, uint16_t m4_us);

void motors_stop(void);

#endif
