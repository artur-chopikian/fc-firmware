#ifndef CRSF_H
#define CRSF_H

#include <stdint.h>

#define CRSF_CHANNEL_COUNT 16

// Pure C, no HAL: the caller passes the time, so the module also builds and runs on a PC
void crsf_process_byte(uint8_t b, uint32_t now_ms);

uint16_t crsf_channel(uint8_t i);

uint8_t crsf_link_ok(uint32_t now_ms);

uint16_t crsf_to_us(uint16_t v);

// For measuring the link: RC frames received so far, and the longest gap between two
// of them since the previous call (which resets it), in ms.
uint32_t crsf_rc_frame_count(void);

uint32_t crsf_take_max_gap(void);

#define CRSF_BATTERY_FRAME_LEN 12

// Battery sensor frame for the radio, written into buf. Only the voltage is measured here;
// current, mAh and remaining go out as 0. The radio shows the voltage as RxBt.
void crsf_battery_frame(uint8_t *buf, float volts);

#endif
