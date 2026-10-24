#ifndef SDLOG_H
#define SDLOG_H

#include <stdint.h>

// The blackbox on the SD card: one file per power-up, LOGnnnn.BIN, every arm session in it.
//
// All FAT work happens in sdlog_init(), at boot: the file is created, given one contiguous
// region with f_expand() and erased, then closed. From then on the loop only appends to a
// RAM ring, and sdlog_poll() moves whole sectors from the ring to the next sectors of that
// region with DMA. Nothing in the loop ever waits for the card; if the card stalls longer
// than the ring lasts, records are dropped and counted, and the aircraft flies on.
//
// While it is written, the file is the region's full size in the directory; the records end
// where the erased sectors begin, which tools/blackbox_decode.py finds. At the next boot, or
// in USB storage mode, it is cut to the records.

enum sdlog_state {
    SDLOG_OFF,       // no card, or the boot-time setup failed: see `fresult`
    SDLOG_RECORDING,
    SDLOG_FULL,      // the region is used up
    SDLOG_FAILED,    // a write failed; nothing more is written until the next boot
};

struct sdlog_status {
    uint8_t state;      // enum sdlog_state
    uint8_t fresult;    // FatFs FRESULT of the setup (ff.h), 0 is FR_OK
    uint16_t file;      // the nnnn of LOGnnnn.BIN
    uint32_t setup_ms;  // how long sdlog_init() took
    uint32_t written;   // bytes on the card
    uint32_t dropped;   // records that found the ring full
};

// Boot only, before the loop and the watchdog: blocks for as long as the card needs.
void sdlog_init(void);

// Queues a record. Never blocks; takes it whole or drops it whole.
void sdlog_write(const void *data, uint32_t len);

// Once per loop cycle. `armed` tells it when a session ends, so its tail is written then.
void sdlog_poll(uint8_t armed);

// Nothing queued and nothing in flight: the log on the card is complete
int sdlog_idle(void);

// For USB storage mode: mounts the card, cuts the newest log to its records - or deletes it
// if it was never written - and unmounts. Returns a FatFs FRESULT. Blocking.
uint8_t sdlog_prepare_for_host(void);

const struct sdlog_status *sdlog_status(void);

#endif
