#ifndef PID_H
#define PID_H

// Rate PID for one axis: how fast we want to turn against how fast we turn, out
// comes a correction for the mixer. One struct per axis. Pure math, no HAL.
//
// Built up one term at a time: P, then D, then D's low-pass, then I.

struct pid {
    float kp;               // correction per deg/s of error
    float kd;               // correction per deg/s^2 of the gyro's own change
    float prev_measurement; // last call's gyro, deg/s: D needs the change
};

void pid_init(struct pid *pid, float kp, float kd);

// setpoint and measurement in deg/s, dt in seconds. Returns the correction,
// on the mixer's scale (throttle is 0 to 1).
float pid_update(struct pid *pid, float setpoint, float measurement, float dt);

#endif
