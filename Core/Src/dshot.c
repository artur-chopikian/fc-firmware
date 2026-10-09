#include "dshot.h"
#include "tim.h"

#define DSHOT_BUF_LEN 19   // 1 pre-bit + 16 data bits + 2 post-bits
#define DSHOT_BIT_1  600   // 75 % of 800 ticks
#define DSHOT_BIT_0  300   // 37.5 % of 800 ticks

// Bench probe. M3 is the board's S4 pad, and it only reaches the ESC through a 1 mm connector no
// probe can grip, so for measurement the frame goes out on TIM5_CH3 instead: same timer, same ARR,
// same DMA stream, but the pin is PA2, the open S5 pad. CH4 (PA3, S6) is configured too and is one
// edit away if S5 turns out awkward to solder. Set DSHOT_PROBE to 0 to drive the ESC again.
#define DSHOT_PROBE 1

#if DSHOT_PROBE
#define DSHOT_CHANNEL TIM_CHANNEL_3
#define DSHOT_CCER_EN TIM_CCER_CC3E
#define DSHOT_CCR     CCR3
#else
#define DSHOT_CHANNEL TIM_CHANNEL_1
#define DSHOT_CCER_EN TIM_CCER_CC1E
#define DSHOT_CCR     CCR1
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

// Starts one frame on the channel DSHOT_PROBE selects. DMA feeds the timer; the CPU is
// free the moment this returns, and the frame is on the wire 63 us later.
HAL_StatusTypeDef dshot_send(uint16_t value, uint8_t telemetry) {
    dshot_fill(dshot_frame(value, telemetry));

    // Driven from the update event, not the compare event: an update happens exactly once per bit
    // period whatever CCR holds, while a compare event can go missing when CCR is 0. Betaflight and
    // ArduPilot both hang DShot off the update request for that reason.
    __HAL_TIM_DISABLE(&htim5);
    __HAL_TIM_DISABLE_DMA(&htim5, TIM_DMA_UPDATE);
    HAL_DMA_Abort(htim5.hdma[TIM_DMA_ID_UPDATE]);

    __HAL_TIM_SET_COUNTER(&htim5, 0);
    __HAL_TIM_SET_COMPARE(&htim5, DSHOT_CHANNEL, 0);
    htim5.Instance->CCER |= DSHOT_CCER_EN;

    const HAL_StatusTypeDef status = HAL_DMA_Start_IT(htim5.hdma[TIM_DMA_ID_UPDATE],
                                                      (uint32_t) dshot_buf,
                                                      (uint32_t) &htim5.Instance->DSHOT_CCR,
                                                      DSHOT_BUF_LEN);
    if (status != HAL_OK) {
        return status;
    }

    __HAL_TIM_ENABLE_DMA(&htim5, TIM_DMA_UPDATE);
    __HAL_TIM_ENABLE(&htim5);
    return HAL_OK;
}

// Temporary: the DMA buffer must land in RAM_D2, which DMA1 can reach. Checked from the running board.
uint32_t dshot_buf_addr(void) {
    return (uint32_t) dshot_buf;
}
