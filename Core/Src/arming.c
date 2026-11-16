#include "arming.h"
#include "crsf.h"

#define ARM_SWITCH_ON 1000
#define THROTTLE_LOW 300

static volatile uint8_t armed = 0;
static uint8_t arm_allowed = 0;

void arming_update(uint32_t now_ms, uint8_t level) {
    uint8_t link = crsf_link_ok(now_ms);
    uint16_t sw = crsf_channel(4);
    uint16_t thr = crsf_channel(2);

    if (!link) {
        armed = 0;
        arm_allowed = 0;
        return;
    }

    if (sw < ARM_SWITCH_ON) {
        armed = 0;
        arm_allowed = 1;
        return;
    }

    if (!armed && arm_allowed && !level) {
        arm_allowed = 0;
    }
    if (!armed && arm_allowed && thr < THROTTLE_LOW) {
        armed = 1;
    }
}

uint8_t arming_is_armed(void) {
    return armed;
}
