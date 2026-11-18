#include "notch.h"
#include <math.h>

// RBJ Audio EQ Cookbook notch, direct form I.
void notch_set(struct notch_coef *c, float centre_hz, float width_hz, float fs_hz) {
    const float w0 = 2.0f * 3.14159265f * centre_hz / fs_hz;
    const float alpha = sinf(w0) * width_hz / (2.0f * centre_hz); // sin(w0) / 2Q, Q = centre / width
    const float cosw = cosf(w0);
    const float a0 = 1.0f + alpha;
    c->b0 = 1.0f / a0;
    c->b1 = -2.0f * cosw / a0;
    c->b2 = 1.0f / a0;
    c->a1 = -2.0f * cosw / a0;
    c->a2 = (1.0f - alpha) / a0;
}

float notch_apply(const struct notch_coef *c, struct notch_state *s, float x) {
    const float y = c->b0 * x + c->b1 * s->x1 + c->b2 * s->x2 - c->a1 * s->y1 - c->a2 * s->y2;
    s->x2 = s->x1;
    s->x1 = x;
    s->y2 = s->y1;
    s->y1 = y;
    return y;
}
