#ifndef IMU_H
#define IMU_H

#include <stdint.h>

#include "stm32h7xx_hal.h"

void imu_init(void);

void imu_write(uint8_t reg, uint8_t value);

uint8_t imu_read(uint8_t reg);

// Raw sensor LSB, already in the body frame (x forward, y right, z down):
// gyro 16.4 per deg/s at +-2000 dps, accel 2048 per g at +-16 g.
HAL_StatusTypeDef imu_read_sample(int16_t gyro[3], int16_t accel[3]);

#endif
