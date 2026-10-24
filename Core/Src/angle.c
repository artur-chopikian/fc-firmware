#include "angle.h"
#include "clamp.h"

float angle_to_rate(float target, float angle, float kp, float rate_max) {
    // Held by hand far off level on the bench, the error is large; past the acro
    // rate the setpoint means nothing the aircraft has ever been asked to do.
    return clampf(kp * (target - angle), -rate_max, rate_max);
}
