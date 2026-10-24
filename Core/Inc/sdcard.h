#ifndef SDCARD_H
#define SDCARD_H

#include <stdint.h>

// The microSD card on SDMMC1. Two ways in:
// - FatFs's disk interface (diskio.h, implemented in sdcard.c): polled, blocking, boot only.
// - sdcard_write_start() / sdcard_poll(): DMA, never waits, for the control loop.
//
// Nothing here may stop the aircraft: a missing or failed card is a return value, never
// Error_Handler(). That is why CubeMX does not call MX_SDMMC1_SD_Init() from main().

// Erases sectors first..last, inclusive, and waits for the card. Blocking: boot only.
// Returns 1 on success.
int sdcard_erase(uint32_t first, uint32_t last);

// Starts a DMA write of `count` sectors and returns at once. `data` must stay untouched
// until sdcard_poll() stops answering SDCARD_BUSY, and must not be in DTCM.
// Returns 1 if the transfer started.
int sdcard_write_start(uint32_t sector, const uint8_t *data, uint32_t count);

enum sdcard_io {
    SDCARD_IDLE,   // ready for the next write
    SDCARD_BUSY,   // the transfer is running, or the card is programming what it got
    SDCARD_FAILED, // the transfer failed, or the card never came back; stays failed
};

// Where the last write is. Costs one CMD13 (a few us) while the card programs.
enum sdcard_io sdcard_poll(void);

// Longest the SDMMC1 interrupt has run, in us. It preempts the loop, so it must stay short.
uint32_t sdcard_irq_max_us(void);

#endif
