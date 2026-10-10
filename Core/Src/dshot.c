#include "dshot.h"
#include "tim.h"

// A bench tool, not flight code. Nothing in the control loop calls this: the ESCs keep their motor
// direction themselves, so the aircraft flies on plain PWM. It is kept because the job comes back
// whenever an ESC is replaced, and because it took three days to get right.
//
// Before using it, TIM5 (and TIM8, for M1 or M2) has to be put on DShot timing in the .ioc:
// Prescaler 0, Counter Period 799, Pulse 0. Both are at 239 / 3999 here, which is 250 Hz PWM.
// docs/notes/stages/4-motors-pwm.md has the whole procedure.

#define DSHOT_BUF_LEN 19   // 1 pre-bit + 16 data bits + 2 post-bits
#define DSHOT_BIT_1  600   // 75 % of 800 ticks
#define DSHOT_BIT_0  300   // 37.5 % of 800 ticks

// Which output the frame goes to. M3 (PA0, TIM5_CH1) is the default because it is the one that reaches
// the ESC over S4. DSHOT_ON_TIM8 moves it to M2 (PB1, TIM8_CH3N); DSHOT_PROBE to the S5 pad, where a
// logic analyser can reach it, which needs PA2 configured as TIM5_CH3.
#define DSHOT_ON_TIM8 0
#define DSHOT_PROBE 0

#if DSHOT_ON_TIM8
// TIM8 is an advanced-control timer. Its outputs stay dead unless MOE is set in BDTR, and a
// complementary pin answers to CC3NE rather than CC3E - either one missing and the timer counts
// happily with nothing on the pin.
#define DSHOT_TIM     (&htim8)
#define DSHOT_CHANNEL TIM_CHANNEL_3
#define DSHOT_CCER_EN TIM_CCER_CC3NE
#define DSHOT_CCR     CCR3
#define DSHOT_NEEDS_MOE 1
#elif DSHOT_PROBE
#define DSHOT_TIM     (&htim5)
#define DSHOT_CHANNEL TIM_CHANNEL_3
#define DSHOT_CCER_EN TIM_CCER_CC3E
#define DSHOT_CCR     CCR3
#define DSHOT_NEEDS_MOE 0
#else
#define DSHOT_TIM     (&htim5)
#define DSHOT_CHANNEL TIM_CHANNEL_1
#define DSHOT_CCER_EN TIM_CCER_CC1E
#define DSHOT_CCR     CCR1
#define DSHOT_NEEDS_MOE 0
#endif

// DMA1 lives in domain D2 and cannot reach DTCMRAM, where the linker puts everything by default
static uint32_t dshot_buf[DSHOT_BUF_LEN] __attribute__((section(".dma_buffer")));

// 16-bit DShot frame: 11 bits of value, 1 telemetry bit, 4 bits of CRC, MSB first.
// Value 0 stops the motor, 1-47 are commands, 48-2047 is throttle.
uint16_t dshot_frame(uint16_t value, uint8_t telemetry) {
    const uint16_t v = ((value & 0x7FF) << 1) | (telemetry & 0x1);
    const uint16_t crc = (v ^ (v >> 4) ^ (v >> 8)) & 0x0F;
    return (v << 4) | crc;
}

// One CCR value per bit period. Frame bits go out MSB first; the entries around
// them stay 0 so the line rests low and the ESC can see where the frame starts.
static void dshot_fill(uint16_t frame) {
    dshot_buf[0] = 0;

    for (int i = 0; i < 16; i++) {
        dshot_buf[1 + i] = ((frame >> (15 - i)) & 1) ? DSHOT_BIT_1 : DSHOT_BIT_0;
    }

    dshot_buf[17] = 0;
    dshot_buf[18] = 0;
}

// Starts one frame on the channel the switches above select. DMA feeds the timer; the CPU is
// free the moment this returns, and the frame is on the wire 63 us later.
HAL_StatusTypeDef dshot_send(uint16_t value, uint8_t telemetry) {
    dshot_fill(dshot_frame(value, telemetry));

    // Driven from the update event, not the compare event: an update happens exactly once per bit
    // period whatever CCR holds, while a compare event can go missing when CCR is 0. Betaflight and
    // ArduPilot both hang DShot off the update request for that reason.
    __HAL_TIM_DISABLE(DSHOT_TIM);
    __HAL_TIM_DISABLE_DMA(DSHOT_TIM, TIM_DMA_UPDATE);
    HAL_DMA_Abort(DSHOT_TIM->hdma[TIM_DMA_ID_UPDATE]);

    __HAL_TIM_SET_COUNTER(DSHOT_TIM, 0);
    __HAL_TIM_SET_COMPARE(DSHOT_TIM, DSHOT_CHANNEL, 0);
    DSHOT_TIM->Instance->CCER |= DSHOT_CCER_EN;
#if DSHOT_NEEDS_MOE
    DSHOT_TIM->Instance->BDTR |= TIM_BDTR_MOE;
#endif

    const HAL_StatusTypeDef status = HAL_DMA_Start_IT(DSHOT_TIM->hdma[TIM_DMA_ID_UPDATE],
                                                      (uint32_t) dshot_buf,
                                                      (uint32_t) &DSHOT_TIM->Instance->DSHOT_CCR,
                                                      DSHOT_BUF_LEN);
    if (status != HAL_OK) {
        return status;
    }

    __HAL_TIM_ENABLE_DMA(DSHOT_TIM, TIM_DMA_UPDATE);
    __HAL_TIM_ENABLE(DSHOT_TIM);
    return HAL_OK;
}

// Temporary: the DMA buffer must land in RAM_D2, which DMA1 can reach. Checked from the running board.
uint32_t dshot_buf_addr(void) {
    return (uint32_t) dshot_buf;
}
