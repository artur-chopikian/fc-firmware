#include "pid.h"
#include "test.h"

#define DT 0.0005f

static void test_no_error_no_correction(void) {
    struct pid pid;
    pid_init(&pid, 0.002f, 0.0f, 1.0f);
    CHECK_NEAR(pid_update(&pid, 150.0f, 150.0f, DT), 0.0, 1e-6);
}

// Asked 200, turning 150: 50 deg/s short, so it pushes toward more.
static void test_p_pushes_toward_the_setpoint(void) {
    struct pid pid;
    pid_init(&pid, 0.002f, 0.0f, 1.0f);
    CHECK_NEAR(pid_update(&pid, 200.0f, 150.0f, DT), 0.1, 1e-6);
}

// Turning faster than asked: the correction reverses.
static void test_p_brakes_an_overshoot(void) {
    struct pid pid;
    pid_init(&pid, 0.002f, 0.0f, 1.0f);
    CHECK_NEAR(pid_update(&pid, 200.0f, 250.0f, DT), -0.1, 1e-6);
}

// Twice the error, twice the correction.
static void test_p_is_proportional(void) {
    struct pid pid;
    pid_init(&pid, 0.002f, 0.0f, 1.0f);
    float small = pid_update(&pid, 10.0f, 0.0f, DT);
    float big = pid_update(&pid, 20.0f, 0.0f, DT);
    CHECK_NEAR(small, 0.02, 1e-6);
    CHECK_NEAR(big, 2.0f * small, 1e-6);
}

// The D tests set kp to 0 so only D answers, and d_alpha to 1 so D is unfiltered.
// The first call has no real previous gyro, so its output is not checked.

// Gyro 100 -> 101 deg/s in one cycle: 2000 deg/s^2 of speeding up, and D brakes it.
static void test_d_brakes_a_speed_up(void) {
    struct pid pid;
    pid_init(&pid, 0.0f, 0.00002f, 1.0f);
    pid_update(&pid, 0.0f, 100.0f, DT);
    CHECK_NEAR(pid_update(&pid, 0.0f, 101.0f, DT), -0.04, 1e-5);
}

static void test_d_pushes_against_a_slow_down(void) {
    struct pid pid;
    pid_init(&pid, 0.0f, 0.00002f, 1.0f);
    pid_update(&pid, 0.0f, 100.0f, DT);
    CHECK_NEAR(pid_update(&pid, 0.0f, 99.0f, DT), 0.04, 1e-5);
}

static void test_d_is_zero_at_a_steady_rate(void) {
    struct pid pid;
    pid_init(&pid, 0.0f, 0.00002f, 1.0f);
    pid_update(&pid, 0.0f, 100.0f, DT);
    CHECK_NEAR(pid_update(&pid, 0.0f, 100.0f, DT), 0.0, 1e-6);
}

// A stick flick moves the setpoint in one cycle; D watches the gyro, so no kick.
static void test_d_ignores_a_setpoint_jump(void) {
    struct pid pid;
    pid_init(&pid, 0.0f, 0.00002f, 1.0f);
    pid_update(&pid, 0.0f, 100.0f, DT);
    CHECK_NEAR(pid_update(&pid, 200.0f, 100.0f, DT), 0.0, 1e-6);
}

#define D_ALPHA 0.086f // 30 Hz at 2 kHz

// One step of sensor noise (1 LSB, 0.06 deg/s) in one cycle: unfiltered, D answers
// it in full; through the low-pass, with only d_alpha of it.
static void test_d_filter_shrinks_a_noise_spike(void) {
    struct pid raw, filt;
    pid_init(&raw, 0.0f, 0.00002f, 1.0f);
    pid_init(&filt, 0.0f, 0.00002f, D_ALPHA);
    pid_update(&raw, 0.0f, 0.0f, DT);
    pid_update(&filt, 0.0f, 0.0f, DT);
    float d_raw = pid_update(&raw, 0.0f, 0.06f, DT);
    float d_filt = pid_update(&filt, 0.0f, 0.06f, DT);
    CHECK_NEAR(d_raw, -0.0024, 1e-6);
    CHECK_NEAR(d_filt, D_ALPHA * d_raw, 1e-7);
}

// A real speed-up lasts many cycles, and the filtered D catches up with it:
// 1 deg/s more every cycle for 0.1 s, nearly twenty filter time constants.
static void test_d_filter_passes_a_steady_speed_up(void) {
    struct pid pid;
    pid_init(&pid, 0.0f, 0.00002f, D_ALPHA);
    float d = 0.0f;
    for (int i = 0; i <= 200; i++) {
        d = pid_update(&pid, 0.0f, (float) i, DT);
    }
    CHECK_NEAR(d, -0.04, 1e-4);
}

int main(void) {
    RUN(test_no_error_no_correction);
    RUN(test_p_pushes_toward_the_setpoint);
    RUN(test_p_brakes_an_overshoot);
    RUN(test_p_is_proportional);
    RUN(test_d_brakes_a_speed_up);
    RUN(test_d_pushes_against_a_slow_down);
    RUN(test_d_is_zero_at_a_steady_rate);
    RUN(test_d_ignores_a_setpoint_jump);
    RUN(test_d_filter_shrinks_a_noise_spike);
    RUN(test_d_filter_passes_a_steady_speed_up);
    return TEST_SUMMARY();
}
