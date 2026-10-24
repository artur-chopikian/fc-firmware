#include "crsf.h"
#include "clamp.h"

#define CRSF_MAX_FRAME 64   // longest CRSF frame; #define because a static const can't size an array in C

static const uint8_t CRSF_SYNC = 0xC8; // address of the flight controller
static const uint8_t CRSF_TYPE_RC_CHANNELS = 0x16;
static const uint8_t CRSF_TYPE_BATTERY = 0x08;
static const uint8_t CRSF_CRC_POLY = 0xD5;
// Held through, on the last sticks: a short gap in the air must not drop the aircraft.
// Between Betaflight (holds 300 ms) and ArduPilot here (RC_FS_TIMEOUT = 1 s).
static const uint32_t CRSF_TIMEOUT_MS = 500;

static uint8_t crsf_buff[CRSF_MAX_FRAME];
static uint8_t crsf_pos = 0;
static volatile uint32_t crsf_frames = 0;
static volatile uint32_t crsf_bad_crc = 0;
static volatile uint8_t crsf_type = 0;
static volatile uint16_t crsf_channels[CRSF_CHANNEL_COUNT];
static volatile uint32_t crsf_last_ms;
static volatile uint8_t crsf_seen;
static volatile uint32_t crsf_rc_frames; // RC channel frames only, for the frame rate
static volatile uint32_t crsf_max_gap_ms; // longest wait between two of them, since last taken

static uint8_t crsf_crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0;
    for (int i = 0; i < len; i++) {
        crc = crc ^ data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ CRSF_CRC_POLY;
            } else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

// 16 × 11-bit channels packed LSB first in 22 bytes
static void crsf_unpack(const uint8_t *payload, uint16_t *channels) {
    uint32_t bits = 0; // up to 10 leftover bits + 8 new ones = 18, too many for uint16_t
    uint8_t nbits = 0, ch = 0;

    for (uint8_t i = 0; i < 22; i++) {
        bits = bits | (payload[i] << nbits);
        nbits += 8;

        while (nbits >= 11) {
            channels[ch] = bits & 0x7FF;
            ch++;
            bits = bits >> 11;
            nbits -= 11;
        }
    }
}

// Frame: [sync] [len] [type] [payload] [crc]; len counts type + payload + crc
void crsf_process_byte(uint8_t b, uint32_t now_ms) {
    if (crsf_pos == 0 && b != CRSF_SYNC) {
        return; // not in a frame yet: wait for the sync byte
    }

    crsf_buff[crsf_pos] = b;
    crsf_pos++;

    if (crsf_pos == 2) {
        const uint8_t len = b;
        if (len < 2 || len > CRSF_MAX_FRAME - 2) {
            crsf_pos = 0; // not a real frame; hunt for the next sync
        }
        return;
    }

    if (crsf_pos < 2 || crsf_pos != crsf_buff[1] + 2) {
        return; // frame still incomplete
    }

    const uint8_t len = crsf_buff[1];
    if (crsf_crc8(&crsf_buff[2], len - 1) == crsf_buff[len + 1]) {
        crsf_type = crsf_buff[2];
        crsf_frames++;

        if (crsf_type == CRSF_TYPE_RC_CHANNELS) {
            // Unpack into a local first: volatile can't be passed as a plain pointer
            uint16_t channels[CRSF_CHANNEL_COUNT];
            crsf_unpack(&crsf_buff[3], channels);
            for (uint8_t i = 0; i < CRSF_CHANNEL_COUNT; i++) {
                crsf_channels[i] = channels[i];
            }
            if (crsf_seen && now_ms - crsf_last_ms > crsf_max_gap_ms) {
                crsf_max_gap_ms = now_ms - crsf_last_ms;
            }
            crsf_rc_frames++;
            crsf_last_ms = now_ms;
            crsf_seen = 1;
        }
    } else {
        crsf_bad_crc++;
    }
    crsf_pos = 0;
}

uint16_t crsf_channel(uint8_t i) {
    if (i >= CRSF_CHANNEL_COUNT) {
        return 0;
    }
    return crsf_channels[i];
}

uint8_t crsf_link_ok(uint32_t now_ms) {
    // Signed: the UART interrupt can stamp a frame one tick after the loop read now_ms,
    // and unsigned that difference is 4 billion ms - a link "lost" for one cycle, which
    // disarmed on the bench several times a minute. Signed, it is -1, and still wraps safely.
    return crsf_seen && (int32_t) (now_ms - crsf_last_ms) < (int32_t) CRSF_TIMEOUT_MS;
}

uint32_t crsf_rc_frame_count(void) {
    return crsf_rc_frames;
}

uint32_t crsf_take_max_gap(void) {
    uint32_t gap = crsf_max_gap_ms;
    crsf_max_gap_ms = 0;
    return gap;
}

uint16_t crsf_to_us(uint16_t v) {
    return 1500 + 5 * (v - 992) / 8;
}

// [sync] [len] [0x08] [V × 10] [A × 10] [mAh, 3 bytes] [%] [crc], big-endian, as Betaflight sends it
void crsf_battery_frame(uint8_t *buf, float volts) {
    // Clamped first: a float cast to uint16_t outside 0..65535 is undefined, not wrapped
    const uint16_t dv = (uint16_t) (clampf(volts, 0.0f, 6553.0f) * 10.0f + 0.5f);
    buf[0] = CRSF_SYNC;
    buf[1] = CRSF_BATTERY_FRAME_LEN - 2;
    buf[2] = CRSF_TYPE_BATTERY;
    buf[3] = dv >> 8;
    buf[4] = dv & 0xFF;
    for (int i = 5; i < 11; i++) {
        buf[i] = 0;
    }
    buf[11] = crsf_crc8(&buf[2], CRSF_BATTERY_FRAME_LEN - 3);
}
