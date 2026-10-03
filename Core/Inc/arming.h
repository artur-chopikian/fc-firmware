#ifndef ARMING_H
#define ARMING_H

#include <stdint.h>

void arming_update(uint32_t now_ms);

uint8_t arming_is_armed(void);

#endif
