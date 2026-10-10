#include "motors.h"
#include "tim.h"

#define MOTOR_MIN_US 1000
#define MOTOR_MAX_US 2000

static uint16_t clamp_us(uint16_t us) {
    if (us > MOTOR_MAX_US) {
        return MOTOR_MAX_US;
    }
    if (us < MOTOR_MIN_US) {
        return MOTOR_MIN_US;
    }
    return us;
}

void motors_set(uint16_t m1_us, uint16_t m2_us, uint16_t m3_us, uint16_t m4_us) {
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, clamp_us(m1_us));
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, clamp_us(m2_us));
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, clamp_us(m3_us));
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, clamp_us(m4_us));
}

void motors_stop(void) {
    motors_set(MOTOR_MIN_US, MOTOR_MIN_US, MOTOR_MIN_US, MOTOR_MIN_US);
}
