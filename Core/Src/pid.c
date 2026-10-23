#include "pid.h"

void pid_init(struct pid *pid, float kp, float ki, float kd, float d_alpha, float i_limit) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->prev_measurement = 0.0f;
    pid->d_alpha = d_alpha;
    pid->d_rate_f = 0.0f;
    pid->integral = 0.0f;
    pid->i_limit = i_limit;
    pid->p_term = 0.0f;
    pid->d_term = 0.0f;
}

void pid_reset(struct pid *pid) {
    pid->integral = 0.0f;
    pid->d_rate_f = 0.0f;
    pid->p_term = 0.0f;
    pid->d_term = 0.0f;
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

    // I is kept in the struct and clamped: a stuck error must not wind it up forever
    pid->integral += pid->ki * err * dt;
    if (pid->integral > pid->i_limit) {
        pid->integral = pid->i_limit;
    } else if (pid->integral < -pid->i_limit) {
        pid->integral = -pid->i_limit;
    }

    pid->p_term = p;
    pid->d_term = d;
    return p + pid->integral + d;
}
