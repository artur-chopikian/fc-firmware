#include "angle.h"

float angle_to_rate(float target, float angle, float kp, float rate_max) {
    float rate = kp * (target - angle);
    // Held by hand far off level on the bench, the error is large; past the acro
    // rate the setpoint means nothing the aircraft has ever been asked to do.
    if (rate > rate_max) {
        rate = rate_max;
    } else if (rate < -rate_max) {
        rate = -rate_max;
    }
    return rate;
}
