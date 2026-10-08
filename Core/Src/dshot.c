#include "dshot.h"
#include "tim.h"

#define DSHOT_BUF_LEN 19   // 1 pre-bit + 16 data bits + 2 post-bits
#define DSHOT_BIT_1  600   // 75 % of 800 ticks
#define DSHOT_BIT_0  300   // 37.5 % of 800 ticks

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

// Starts one frame on M3 (PA0, TIM5_CH1). DMA feeds the timer; the CPU is free
// the moment this returns, and the frame is on the wire 63 us later.
void dshot_send(uint16_t value, uint8_t telemetry) {
    dshot_fill(dshot_frame(value, telemetry));
    HAL_TIM_PWM_Start_DMA(&htim5, TIM_CHANNEL_1, dshot_buf, DSHOT_BUF_LEN);
}

// Temporary: the DMA buffer must land in RAM_D2, which DMA1 can reach. Checked from the running board.
uint32_t dshot_buf_addr(void) {
    return (uint32_t) dshot_buf;
}
