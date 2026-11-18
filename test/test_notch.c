#include "notch.h"
#include "test.h"

#define FS 2000.0f

// Amplitude of a unit sine through the notch, from its RMS after 0.5 s of settling:
// a peak read off samples misses the true peak when they land beside it.
static float amplitude_through(const struct notch_coef *c, float hz) {
    struct notch_state s = {0};
    float sum = 0.0f;
    for (int i = 0; i < 5000; i++) {
        float y = notch_apply(c, &s, sinf(2.0f * 3.14159265f * hz * (float) i / FS));
        if (i >= 1000) {
            sum += y * y;
        }
    }
    return sqrtf(2.0f * sum / 4000.0f);
}

// The gyro's bias and any steady turn must come through untouched.
static void test_dc_passes(void) {
    struct notch_coef c;
    struct notch_state s = {0};
    notch_set(&c, 390.0f, 100.0f, FS);
    float y = 0.0f;
    for (int i = 0; i < 2000; i++) {
        y = notch_apply(&c, &s, 100.0f);
    }
    CHECK_NEAR(y, 100.0, 1e-3);
}

static void test_centre_is_removed(void) {
    struct notch_coef c;
    notch_set(&c, 390.0f, 100.0f, FS);
    CHECK(amplitude_through(&c, 390.0f) < 0.01f);
}

// Motors spread a few tens of Hz around the centre: those are cut too, while
// frequencies well outside the band come through.
static void test_band_around_the_centre(void) {
    struct notch_coef c;
    notch_set(&c, 390.0f, 100.0f, FS);
    CHECK(amplitude_through(&c, 360.0f) < 0.7f);
    CHECK(amplitude_through(&c, 420.0f) < 0.7f);
    CHECK(amplitude_through(&c, 250.0f) > 0.95f);
    CHECK(amplitude_through(&c, 550.0f) > 0.95f);
}

// What the rate loop works with, 50 Hz and below, is left alone.
static void test_control_band_passes(void) {
    struct notch_coef c;
    notch_set(&c, 390.0f, 100.0f, FS);
    CHECK_NEAR(amplitude_through(&c, 50.0f), 1.0, 0.01);
    CHECK_NEAR(amplitude_through(&c, 10.0f), 1.0, 0.01);
}

int main(void) {
    RUN(test_dc_passes);
    RUN(test_centre_is_removed);
    RUN(test_band_around_the_centre);
    RUN(test_control_band_passes);
    return TEST_SUMMARY();
}
