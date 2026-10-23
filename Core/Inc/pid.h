#ifndef PID_H
#define PID_H

// Rate PID for one axis: how fast we want to turn against how fast we turn, out
// comes a correction for the mixer. One struct per axis. Pure math, no HAL.
//
// Built up one term at a time: P, then D, then D's low-pass, then I.

struct pid {
    float kp;               // correction per deg/s of error
    float ki;               // correction per deg/s of error, per second it lasts
    float kd;               // correction per deg/s^2 of the gyro's own change
    float prev_measurement; // last call's gyro, deg/s: D needs the change
    float d_alpha;          // D low-pass: 1 is no filtering; ~0.086 is 30 Hz at 2 kHz
    float d_rate_f;         // the gyro's change after the low-pass, deg/s^2
    float integral;         // the I term itself, on the mixer's scale
    float i_limit;          // |integral| never exceeds this: a stuck error must not wind it up forever
    float p_term;           // last call's P and D, on the mixer's scale - kept for the blackbox,
    float d_term;           // as Betaflight's pidAxisData_t; I is `integral` itself
};

void pid_init(struct pid *pid, float kp, float ki, float kd, float d_alpha, float i_limit);

// Forget the accumulated I and the D filter. Called every cycle while disarmed, so
// the minutes on the ground do not come out as a jolt at take-off. Zeroes p_term and
// d_term too: on the ground the correction is dropped, and the log must show that.
void pid_reset(struct pid *pid);

// setpoint and measurement in deg/s, dt in seconds. Returns the correction,
// on the mixer's scale (throttle is 0 to 1).
float pid_update(struct pid *pid, float setpoint, float measurement, float dt);

#endif
