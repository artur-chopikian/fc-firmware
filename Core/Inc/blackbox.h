#ifndef BLACKBOX_H
#define BLACKBOX_H

#include <stdint.h>

#define BLACKBOX_FLAG_ARMED (1u << 0)
#define BLACKBOX_FLAG_LINK  (1u << 1)

void blackbox_log(uint32_t ticks, uint8_t flags,
                  const int16_t raw[3], const float filt[3],
                  const uint16_t motors[4]);

uint32_t blackbox_seq(void);

#endif
