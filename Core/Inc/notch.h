#ifndef NOTCH_H
#define NOTCH_H

// Biquad notch: removes a band around one frequency and passes the rest, DC included,
// with almost no delay well below it. Used on the gyro against motor noise, the way
// ArduPilot ran INS_HNTCH on this aircraft. Pure math, no HAL.
//
// Coefficients and state are separate, so three axes share one set of coefficients.

struct notch_coef {
    float b0, b1, b2, a1, a2; // normalised by a0
};

struct notch_state {
    float x1, x2, y1, y2;     // the last two inputs and outputs
};

// centre_hz and width_hz (-3 dB band) at sample rate fs_hz; centre must stay below fs/2.
void notch_set(struct notch_coef *c, float centre_hz, float width_hz, float fs_hz);

float notch_apply(const struct notch_coef *c, struct notch_state *s, float x);

#endif
