#include "pid.h"

void pid_init(struct pid *pid, float kp) {
    pid->kp = kp;
}

float pid_update(struct pid *pid, float setpoint, float measurement, float dt) {
    // TODO step 1: the error, then the P term, and return it.
    (void) dt;

    float err = setpoint - measurement;

    return err * pid->kp;
}
