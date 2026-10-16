#include "attitude.h"

void attitude_init(struct attitude *att) {
    att->roll = 0.0f;
    att->pitch = 0.0f;
}

void attitude_update(struct attitude *att, const float gyro[3], const float accel[3], float dt) {
    // TODO step 1: integrate the gyro into roll and pitch.
    // TODO step 2: pull them slowly toward the angles the accel gives.
    (void)att;
    (void)gyro;
    (void)accel;
    (void)dt;
}
