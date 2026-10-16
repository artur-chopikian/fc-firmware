#include <math.h>

#include "attitude.h"
#include "test.h"

#define DEG (3.14159265f / 180.0f)
#define G 9.80665f
#define DT 0.0005f  // 2 kHz, as on the board

// What a still accelerometer reads at this roll and pitch, so the gyro tests
// stay valid once the accel correction goes in.
static void accel_at(float roll, float pitch, float a[3]) {
    a[0] = G * sinf(pitch);
    a[1] = -G * sinf(roll) * cosf(pitch);
    a[2] = -G * cosf(roll) * cosf(pitch);
}

// Spin at a constant body rate for `seconds`, feeding the accel the true attitude.
static void spin(struct attitude *att, float rate_x, float rate_y, float seconds) {
    float gyro[3] = {rate_x, rate_y, 0.0f};
    float roll = 0.0f, pitch = 0.0f, a[3];
    int steps = (int)lroundf(seconds / DT);
    for (int i = 0; i < steps; i++) {
        roll += rate_x * DT;
        pitch += rate_y * DT;
        accel_at(roll, pitch, a);
        attitude_update(att, gyro, a, DT);
    }
}

static void test_init_is_level(void) {
    struct attitude att = {1.0f, 1.0f};
    attitude_init(&att);
    CHECK_NEAR(att.roll, 0.0, 1e-9);
    CHECK_NEAR(att.pitch, 0.0, 1e-9);
}

static void test_still_and_level_stays_level(void) {
    struct attitude att;
    attitude_init(&att);
    spin(&att, 0.0f, 0.0f, 10.0f);
    CHECK_NEAR(att.roll, 0.0, 1e-4);
    CHECK_NEAR(att.pitch, 0.0, 1e-4);
}

static void test_roll_rate_integrates(void) {
    struct attitude att;
    attitude_init(&att);
    spin(&att, 20.0f * DEG, 0.0f, 1.0f);
    CHECK_NEAR(att.roll, 20.0f * DEG, 0.1f * DEG);
    CHECK_NEAR(att.pitch, 0.0, 0.1f * DEG);
}

static void test_pitch_rate_integrates(void) {
    struct attitude att;
    attitude_init(&att);
    spin(&att, 0.0f, -15.0f * DEG, 1.0f);
    CHECK_NEAR(att.roll, 0.0, 0.1f * DEG);
    CHECK_NEAR(att.pitch, -15.0f * DEG, 0.1f * DEG);
}

static void test_there_and_back(void) {
    struct attitude att;
    attitude_init(&att);
    spin(&att, 30.0f * DEG, 0.0f, 1.0f);
    CHECK_NEAR(att.roll, 30.0f * DEG, 0.1f * DEG);
    float gyro[3] = {-30.0f * DEG, 0.0f, 0.0f};
    float a[3];
    for (int i = 0; i < 2000; i++) {
        accel_at(30.0f * DEG - (float)(i + 1) * 30.0f * DEG * DT, 0.0f, a);
        attitude_update(&att, gyro, a, DT);
    }
    CHECK_NEAR(att.roll, 0.0, 0.1f * DEG);
}

int main(void) {
    RUN(test_init_is_level);
    RUN(test_still_and_level_stays_level);
    RUN(test_roll_rate_integrates);
    RUN(test_pitch_rate_integrates);
    RUN(test_there_and_back);
    return TEST_SUMMARY();
}
