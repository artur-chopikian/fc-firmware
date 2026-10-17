#ifndef PID_H
#define PID_H

// Rate PID for one axis: how fast we want to turn against how fast we turn, out
// comes a correction for the mixer. One struct per axis. Pure math, no HAL.
//
// Built up one term at a time: P now, then D with its own low-pass, then I.

struct pid {
    float kp; // correction per deg/s of error
};

void pid_init(struct pid *pid, float kp);

// setpoint and measurement in deg/s, dt in seconds. Returns the correction,
// on the mixer's scale (throttle is 0 to 1).
float pid_update(struct pid *pid, float setpoint, float measurement, float dt);

#endif
