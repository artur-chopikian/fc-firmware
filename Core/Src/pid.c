#include "pid.h"

void pid_init(struct pid *pid, float kp, float kd, float d_alpha) {
    pid->kp = kp;
    pid->kd = kd;
    pid->prev_measurement = 0.0f;
    pid->d_alpha = d_alpha;
    pid->d_rate_f = 0.0f;
}

float pid_update(struct pid *pid, float setpoint, float measurement, float dt) {
    float err = setpoint - measurement;
    float p = err * pid->kp;

    // D from the gyro's change, not the error's: a stick flick jumps the setpoint in one
    // cycle and would kick the motors. Betaflight does the same.
    // Low-passed before kd: dividing by dt multiplies the gyro's noise by 2000.
    float rate_change = (measurement - pid->prev_measurement) / dt;
    pid->d_rate_f = pid->d_rate_f + pid->d_alpha * (rate_change - pid->d_rate_f);
    float d = -pid->kd * pid->d_rate_f;
    pid->prev_measurement = measurement;

    return p + d;
}
