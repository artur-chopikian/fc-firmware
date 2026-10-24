#include "crsf.h"
#include "test.h"

// 23.0 V is 230 decivolts, 0x00E6. The CRC is CRC-8/DVB-S2 over type and payload, worked
// out in Python against the catalogue check value (0xBC for "123456789").
static void test_battery_frame_bytes(void) {
    uint8_t f[CRSF_BATTERY_FRAME_LEN];
    crsf_battery_frame(f, 23.0f);
    const uint8_t want[CRSF_BATTERY_FRAME_LEN] = {0xC8, 10, 0x08, 0x00, 0xE6, 0, 0, 0, 0, 0, 0, 0x56};
    for (int i = 0; i < CRSF_BATTERY_FRAME_LEN; i++) {
        CHECK(f[i] == want[i]);
    }
}

static void test_battery_volts_round_to_a_tenth(void) {
    uint8_t f[CRSF_BATTERY_FRAME_LEN];
    crsf_battery_frame(f, 22.96f);
    CHECK((f[3] << 8 | f[4]) == 230);
    crsf_battery_frame(f, 22.94f);
    CHECK((f[3] << 8 | f[4]) == 229);
}

// A reading under zero must go out as 0, not wrap to 6553 V.
static void test_battery_negative_is_zero(void) {
    uint8_t f[CRSF_BATTERY_FRAME_LEN];
    crsf_battery_frame(f, -0.02f);
    CHECK(f[3] == 0 && f[4] == 0);
}

int main(void) {
    RUN(test_battery_frame_bytes);
    RUN(test_battery_volts_round_to_a_tenth);
    RUN(test_battery_negative_is_zero);
    return TEST_SUMMARY();
}
