#include "pid.h"
#include "test.h"

#define DT 0.0005f

static void test_no_error_no_correction(void) {
    struct pid pid;
    pid_init(&pid, 0.002f);
    CHECK_NEAR(pid_update(&pid, 150.0f, 150.0f, DT), 0.0, 1e-6);
}

// Asked 200, turning 150: 50 deg/s short, so it pushes toward more.
static void test_p_pushes_toward_the_setpoint(void) {
    struct pid pid;
    pid_init(&pid, 0.002f);
    CHECK_NEAR(pid_update(&pid, 200.0f, 150.0f, DT), 0.1, 1e-6);
}

// Turning faster than asked: the correction reverses.
static void test_p_brakes_an_overshoot(void) {
    struct pid pid;
    pid_init(&pid, 0.002f);
    CHECK_NEAR(pid_update(&pid, 200.0f, 250.0f, DT), -0.1, 1e-6);
}

// Twice the error, twice the correction.
static void test_p_is_proportional(void) {
    struct pid pid;
    pid_init(&pid, 0.002f);
    float small = pid_update(&pid, 10.0f, 0.0f, DT);
    float big = pid_update(&pid, 20.0f, 0.0f, DT);
    CHECK_NEAR(small, 0.02, 1e-6);
    CHECK_NEAR(big, 2.0f * small, 1e-6);
}

int main(void) {
    RUN(test_no_error_no_correction);
    RUN(test_p_pushes_toward_the_setpoint);
    RUN(test_p_brakes_an_overshoot);
    RUN(test_p_is_proportional);
    return TEST_SUMMARY();
}
