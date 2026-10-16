#include "attitude.h"
#include <math.h>

void attitude_init(struct attitude *att) {
    att->roll = 0.0f;
    att->pitch = 0.0f;
    att->accel_f[0] = 0.0f;
    att->accel_f[1] = 0.0f;
    att->accel_f[2] = -9.81f;
}

void attitude_update(struct attitude *att, const float gyro[3], const float accel[3], float dt) {
    float sr = sinf(att->roll);
    float cr = cosf(att->roll);
    float tp = tanf(att->pitch);

    float roll_rate = gyro[0] + (gyro[1] * sr + gyro[2] * cr) * tp;
    float pitch_rate = gyro[1] * cr - gyro[2] * sr;

    att->roll += roll_rate * dt;
    att->pitch += pitch_rate * dt;

    float k = 5.6e-5f;
    float alpha = 0.03f;

    for (int i = 0; i < 3; i++) {
        att->accel_f[i] = att->accel_f[i] + alpha * (accel[i] - att->accel_f[i]);
    }

    float accel_roll = atan2f(-att->accel_f[1], -att->accel_f[2]);
    float accel_pitch = atan2f(att->accel_f[0],
                               sqrtf(att->accel_f[1] * att->accel_f[1] + att->accel_f[2] * att->accel_f[2]));

    att->roll += k * (accel_roll - att->roll);
    att->pitch += k * (accel_pitch - att->pitch);
}
