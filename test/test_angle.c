#include "angle.h"
#include "test.h"

#define KP 4.5f
#define RATE_MAX 360.0f

static void test_level_and_asked_level_is_still(void) {
    CHECK_NEAR(angle_to_rate(0.0f, 0.0f, KP, RATE_MAX), 0.0, 1e-6);
}

// Right side down 10 deg, stick centred: roll left, at 45 deg/s.
static void test_tilted_right_rolls_back_left(void) {
    CHECK_NEAR(angle_to_rate(0.0f, 10.0f, KP, RATE_MAX), -45.0, 1e-4);
}

// Full stick right from level: roll right, fast at first.
static void test_asked_a_tilt_turns_toward_it(void) {
    CHECK_NEAR(angle_to_rate(30.0f, 0.0f, KP, RATE_MAX), 135.0, 1e-4);
}

// Nearly there: the turn slows, so it does not sail past the target.
static void test_slows_down_near_the_target(void) {
    CHECK_NEAR(angle_to_rate(30.0f, 28.0f, KP, RATE_MAX), 9.0, 1e-4);
}

// Held on its side by hand: 4.5 * 90 would be 405, more than acro ever asks.
static void test_a_large_error_is_capped(void) {
    CHECK_NEAR(angle_to_rate(0.0f, 90.0f, KP, RATE_MAX), -360.0, 1e-4);
    CHECK_NEAR(angle_to_rate(0.0f, -90.0f, KP, RATE_MAX), 360.0, 1e-4);
}

int main(void) {
    RUN(test_level_and_asked_level_is_still);
    RUN(test_tilted_right_rolls_back_left);
    RUN(test_asked_a_tilt_turns_toward_it);
    RUN(test_slows_down_near_the_target);
    RUN(test_a_large_error_is_capped);
    return TEST_SUMMARY();
}
