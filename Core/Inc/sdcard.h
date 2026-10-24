#ifndef SDCARD_H
#define SDCARD_H

#include <stdint.h>

// The microSD card on SDMMC1, as FatFs's disk (diskio.h is implemented in sdcard.c).
// Nothing here may stop the aircraft: a missing or failed card is an error code, never
// Error_Handler(). That is why CubeMX does not call MX_SDMMC1_SD_Init() from main().
//
// Transfers are polled and block the caller. Fine at boot; the flight logger will need
// a writer that does not.

// Mounts the card and writes FCTEST.TXT with what the card reports about itself.
// Returns a FatFs FRESULT (ff.h): 0 is FR_OK, 3 FR_NOT_READY is no card or no answer,
// 13 FR_NO_FILESYSTEM is a card that is not FAT32 or exFAT.
uint8_t sdcard_write_test(void);

#endif
