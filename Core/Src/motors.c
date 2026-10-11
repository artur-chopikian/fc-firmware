#include "motors.h"

#include <string.h>

#include "tim.h"

#define MOTOR_MIN_US 1000
#define MOTOR_MAX_US 2000

// What actually reached the timers, after clamping. The blackbox logs this rather
// than what main.c asked for, or a clamp would be invisible in the log.
static uint16_t applied[4];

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
    applied[0] = clamp_us(m1_us);
    applied[1] = clamp_us(m2_us);
    applied[2] = clamp_us(m3_us);
    applied[3] = clamp_us(m4_us);

    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, applied[0]);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, applied[1]);
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, applied[2]);
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, applied[3]);
}

void motors_stop(void) {
    motors_set(MOTOR_MIN_US, MOTOR_MIN_US, MOTOR_MIN_US, MOTOR_MIN_US);
}

void motors_get(uint16_t out[4]) {
    memcpy(out, applied, sizeof applied);
}
