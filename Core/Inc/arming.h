#ifndef ARMING_H
#define ARMING_H

#include <stdint.h>

// level: the attitude estimate is near level. Checked only at the moment of arming: refused,
// the switch has to go down and up again, so the aircraft never arms later on its own.
void arming_update(uint32_t now_ms, uint8_t level);

uint8_t arming_is_armed(void);

#endif
