#ifndef ANGLE_H
#define ANGLE_H

// Angle mode: the stick asks for a tilt, and the error to it becomes the rate loop's
// setpoint. One P term, as ArduPilot's ATC_ANG_RLL/PIT_P. Pure math, no HAL.

// target and angle in deg, kp in (deg/s) per deg. Returns deg/s, within +-rate_max.
float angle_to_rate(float target, float angle, float kp, float rate_max);

#endif
