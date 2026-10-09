#ifndef DSHOT_H
#define DSHOT_H

#include <stdint.h>
#include "stm32h7xx_hal.h"

// Special commands. They are only acted on while the motor is stopped, and the ones
// used here have to arrive six times in a row before the ESC does anything.
#define DSHOT_CMD_MOTOR_STOP               0
#define DSHOT_CMD_BEEP5                    5
// 7 and 8 take effect at once and are forgotten at power-off; 20 and 21 change the stored
// setting, which then needs SAVE_SETTINGS to reach the EEPROM.
#define DSHOT_CMD_SPIN_DIRECTION_1         7
#define DSHOT_CMD_SPIN_DIRECTION_2         8
#define DSHOT_CMD_SAVE_SETTINGS           12
#define DSHOT_CMD_SPIN_DIRECTION_NORMAL   20
#define DSHOT_CMD_SPIN_DIRECTION_REVERSED 21

uint16_t dshot_frame(uint16_t value, uint8_t telemetry);

// Returns what HAL made of the transfer: a silent HAL_BUSY looks exactly like a dead ESC
HAL_StatusTypeDef dshot_send(uint16_t value, uint8_t telemetry);

uint32_t dshot_buf_addr(void);

#endif
