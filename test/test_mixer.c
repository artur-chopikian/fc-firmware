#include "mixer.h"
#include "test.h"

#define M1 0
#define M2 1
#define M3 2
#define M4 3

static void test_no_correction_is_plain_throttle(void) {
    float out[4];
    mixer_mix(0.5f, 0.0f, 0.0f, 0.0f, 1.0f, out);
    for (int i = 0; i < 4; i++) {
        CHECK_NEAR(out[i], 0.5, 1e-6);
    }
}

// Right side down: the left motors push harder.
static void test_roll_right_raises_the_left_side(void) {
    float out[4];
    mixer_mix(0.5f, 0.1f, 0.0f, 0.0f, 1.0f, out);
    CHECK_NEAR(out[M1], 0.4, 1e-6);
    CHECK_NEAR(out[M2], 0.4, 1e-6);
    CHECK_NEAR(out[M3], 0.6, 1e-6);
    CHECK_NEAR(out[M4], 0.6, 1e-6);
}

// Nose up: the front motors push harder.
static void test_pitch_up_raises_the_front(void) {
    float out[4];
    mixer_mix(0.5f, 0.0f, 0.1f, 0.0f, 1.0f, out);
    CHECK_NEAR(out[M1], 0.4, 1e-6);
    CHECK_NEAR(out[M2], 0.6, 1e-6);
    CHECK_NEAR(out[M3], 0.4, 1e-6);
    CHECK_NEAR(out[M4], 0.6, 1e-6);
}

// Nose right is clockwise from above. The frame turns against its props, so the
// CCW pair (M1, M4) speeds up and the CW pair (M2, M3) slows down.
static void test_yaw_right_speeds_up_the_ccw_pair(void) {
    float out[4];
    mixer_mix(0.5f, 0.0f, 0.0f, 0.1f, 1.0f, out);
    CHECK_NEAR(out[M1], 0.6, 1e-6);
    CHECK_NEAR(out[M2], 0.4, 1e-6);
    CHECK_NEAR(out[M3], 0.4, 1e-6);
    CHECK_NEAR(out[M4], 0.6, 1e-6);
}

// A correction only moves thrust between motors; the total stays 4 x throttle.
static void test_corrections_keep_total_thrust(void) {
    float out[4];
    mixer_mix(0.5f, 0.07f, -0.05f, 0.03f, 1.0f, out);
    CHECK_NEAR(out[M1] + out[M2] + out[M3] + out[M4], 2.0, 1e-5);
}

static void test_outputs_stay_between_0_and_1(void) {
    float out[4];
    mixer_mix(0.95f, 0.2f, 0.0f, 0.0f, 1.0f, out);
    CHECK_NEAR(out[M3], 1.0, 1e-6);
    CHECK_NEAR(out[M4], 1.0, 1e-6);

    mixer_mix(0.05f, 0.2f, 0.0f, 0.0f, 1.0f, out);
    CHECK_NEAR(out[M1], 0.0, 1e-6);
    CHECK_NEAR(out[M2], 0.0, 1e-6);
}

// The rig's ceiling: a held axis winds I up, and no motor may follow it past max_out.
static void test_max_out_caps_every_motor(void) {
    float out[4];
    mixer_mix(0.4f, 0.25f, 0.25f, 0.0f, 0.55f, out);
    CHECK_NEAR(out[M4], 0.55, 1e-6); // 0.4 + 0.25 + 0.25 would be 0.9
    CHECK_NEAR(out[M1], 0.0, 1e-6);
    mixer_mix(0.4f, 0.1f, 0.0f, 0.0f, 0.55f, out);
    CHECK_NEAR(out[M3], 0.5, 1e-6); // under the ceiling: untouched
}

int main(void) {
    RUN(test_no_correction_is_plain_throttle);
    RUN(test_roll_right_raises_the_left_side);
    RUN(test_pitch_up_raises_the_front);
    RUN(test_yaw_right_speeds_up_the_ccw_pair);
    RUN(test_corrections_keep_total_thrust);
    RUN(test_outputs_stay_between_0_and_1);
    RUN(test_max_out_caps_every_motor);
    return TEST_SUMMARY();
}
