#ifndef ATTITUDE_H
#define ATTITUDE_H

// Attitude estimate from gyro and accel. Pure math, no HAL: the same file builds
// into the firmware and into the host tests and log replay (make test, make replay).
//
// Body frame is FRD: x forward, y right, z down. At rest the accel reads about
// (0, 0, -9.81): it measures the push of whatever holds the board up, not gravity.

struct attitude {
    float roll; // rad, right side down is positive
    float pitch; // rad, nose up is positive
    float accel_f[3];
};

void attitude_init(struct attitude *att);

// gyro in rad/s, accel in m/s^2, dt in seconds since the previous call.
void attitude_update(struct attitude *att, const float gyro[3], const float accel[3], float dt);

#endif
