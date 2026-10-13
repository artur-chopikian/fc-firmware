#include "imu.h"
#include "main.h"   // IMU_CS_Pin, IMU_CS_GPIO_Port
#include "spi.h"    // hspi1

static const uint8_t GYRO_DATA_X1 = 0x25; // X1..Z0 follow at 0x25..0x2A, read in one burst

static const uint8_t PWR_MGMT0 = 0x4E;
static const uint8_t GYRO_CONFIG0 = 0x4F;

static const uint8_t ACCEL_CONFIG0 = 0x50;

void imu_init(void) {
    imu_write(PWR_MGMT0, 0x0F); // gyro + accel to Low Noise
    HAL_Delay(1); // 200 us min after OFF->LN (DS-000347 14.36); HAL_Delay granularity is 1 ms

    imu_write(GYRO_CONFIG0, 0x05); // +-2000 dps, ODR 2 kHz - matches the 2 kHz TIM6 loop
    imu_write(ACCEL_CONFIG0, 0x06); // +-16 g, ODR 1 kHz - the reset value, written to make it explicit

    // The gyro's drive mass spins up to 27 kHz before any reading means anything:
    // 30 ms typ (DS-000347 Table 1), characterised not tested, no max given - hence the margin.
    HAL_Delay(50);
}

void imu_write(uint8_t reg, uint8_t value) {
    const uint8_t tx[2] = {reg & 0x7F, value}; // bit 7 = 0 means write
    uint8_t rx[2];

    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof tx, 1);
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
}

uint8_t imu_read(uint8_t reg) {
    const uint8_t tx[2] = {reg | 0x80, 0x00}; // bit 7 = 1 means read; the second byte only clocks the answer out
    uint8_t rx[2];

    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof tx, 1);
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

    return rx[1];
}

HAL_StatusTypeDef imu_read_gyro(int16_t *gx, int16_t *gy, int16_t *gz) {
    const uint8_t tx[7] = {GYRO_DATA_X1 | 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint8_t rx[7];

    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
    // Called from the 2 kHz ISR, so the timeout is 1 ms: one stall costs two control cycles.
    // A failure returns here before rx[] is unpacked, so the caller never sees stale samples.
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof tx, 1);
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
    if (status != HAL_OK) {
        return status;
    }

    const int16_t raw_x = (int16_t) ((rx[1] << 8) | rx[2]);
    const int16_t raw_y = (int16_t) ((rx[3] << 8) | rx[4]);

    // The IMU is mounted yawed 180° on the board: X and Y flip, Z stays (checked by tilting, 2026-09-26)
    *gx = (int16_t) -raw_x;
    *gy = (int16_t) -raw_y;
    *gz = (int16_t) ((rx[5] << 8) | rx[6]);

    return HAL_OK;
}
