#ifndef IMU_H
#define IMU_H

#include <stdint.h>

void imu_init(void);

void imu_write(uint8_t reg, uint8_t value);

uint8_t imu_read(uint8_t reg);

void imu_read_gyro(int16_t *gx, int16_t *gy, int16_t *gz);

#endif
