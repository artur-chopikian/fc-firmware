#include "pid.h"

void pid_init(struct pid *pid, float kp, float kd) {
    pid->kp = kp;
    pid->kd = kd;
    pid->prev_measurement = 0.0f;
}

float pid_update(struct pid *pid, float setpoint, float measurement, float dt) {
    float err = setpoint - measurement;
    float p = err * pid->kp;

    // D from the gyro's change, not the error's: a stick flick jumps the setpoint in one
    // cycle and would kick the motors. Betaflight does the same.
    float d = -pid->kd * ((measurement - pid->prev_measurement) / dt);
    pid->prev_measurement = measurement;

    return p + d;
}
