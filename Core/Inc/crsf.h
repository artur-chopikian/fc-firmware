#ifndef CRSF_H
#define CRSF_H

#include <stdint.h>

#define CRSF_CHANNEL_COUNT 16

// Pure C, no HAL: the caller passes the time, so the module also builds and runs on a PC
void crsf_process_byte(uint8_t b, uint32_t now_ms);

uint16_t crsf_channel(uint8_t i);

uint8_t crsf_link_ok(uint32_t now_ms);

uint16_t crsf_to_us(uint16_t v);

#endif
