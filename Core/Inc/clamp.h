#ifndef CLAMP_H
#define CLAMP_H

// v held to lo..hi; lo <= hi is the caller's to keep. Two compares rather than
// fminf/fmaxf, which on this newlib may be library calls, as lrintf turned out to be.
static inline float clampf(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

#endif
