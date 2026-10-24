#include "sdlog.h"

#include <stdio.h>
#include <string.h>
#include "main.h"
#include "ff.h"
#include "sdcard.h"

#define SECTOR 512u
// 64 KB holds 0.5 s of records at 128 kB/s, past the 250 ms+ a card can stall for
#define RING_SECTORS 128u
#define RING_BYTES (RING_SECTORS * SECTOR)
// While armed, write in batches: a card takes one long multi-block write far better than
// many short ones. 16 sectors is 62 ms of records; 64 is ~3 ms on a 4-bit bus at 20 MHz.
#define BATCH_SECTORS 16u
#define MAX_SECTORS 64u
// 128 MB, ~17 minutes at 128 kB/s
#define LOG_SECTORS (128u * 1024u * 1024u / SECTOR)
#define LOG_MAX 9999u

static uint8_t ring[RING_BYTES] __attribute__((section(".sdmmc_buffer"), aligned(32)));

// Bytes since boot, counters that only grow. Their difference is what the ring holds,
// and it stays right across the 2^32 wrap because RING_BYTES divides 2^32.
static uint32_t head;     // queued by the loop
static uint32_t tail;     // on the card
static uint32_t inflight; // in the transfer now running

static uint32_t region; // the log file's first sector on the card
static uint32_t next;   // sectors of the region written so far
static uint8_t was_armed;
static struct sdlog_status st;

static void log_name(char name[13], uint16_t n) {
    snprintf(name, 13, "LOG%04u.BIN", n);
}

// The nnnn of a LOGnnnn.BIN name, or 0 for any other name
static uint16_t log_number(const char *name) {
    if (strlen(name) != 11 || strncmp(name, "LOG", 3) != 0 || strcmp(name + 7, ".BIN") != 0) {
        return 0;
    }
    uint16_t n = 0;
    for (int i = 3; i < 7; i++) {
        if (name[i] < '0' || name[i] > '9') {
            return 0;
        }
        n = (uint16_t) (n * 10u + (uint16_t) (name[i] - '0'));
    }
    return n;
}

static FRESULT newest_log(uint16_t *newest) {
    static DIR dir;
    static FILINFO info; // holds a 256-byte long name
    *newest = 0;
    FRESULT res = f_opendir(&dir, "/");
    if (res != FR_OK) {
        return res;
    }
    for (;;) {
        res = f_readdir(&dir, &info);
        if (res != FR_OK || info.fname[0] == '\0') {
            break;
        }
        const uint16_t n = log_number(info.fname);
        if (n > *newest) {
            *newest = n;
        }
    }
    f_closedir(&dir);
    return res;
}

// A log the loop never wrote to is still erased: its first sector all 0x00 or all 0xFF,
// whichever the card erases to. It is taken again, so boots on the bench do not leave a
// trail of empty 128 MB files.
static int never_written(uint16_t n) {
    static FIL file;
    char name[13];
    UINT got = 0;
    log_name(name, n);
    if (f_open(&file, name, FA_READ) != FR_OK) {
        return 0;
    }
    const FRESULT res = f_read(&file, ring, SECTOR, &got); // the ring is free until logging starts
    f_close(&file);
    if (res != FR_OK || got != SECTOR) {
        return 0;
    }
    for (uint32_t i = 1; i < SECTOR; i++) {
        if (ring[i] != ring[0]) {
            return 0;
        }
    }
    return ring[0] == 0x00 || ring[0] == 0xFF;
}

static FRESULT setup(void) {
    static FATFS fs;
    static FIL file;
    char name[13];

    FRESULT res = f_mount(&fs, "", 1); // 1: mount now, so a missing card shows here
    if (res != FR_OK) {
        return res;
    }
    uint16_t n;
    res = newest_log(&n);
    if (res != FR_OK) {
        return res;
    }
    if (n == 0 || !never_written(n)) {
        n++;
    }
    if (n > LOG_MAX) {
        return FR_DENIED;
    }
    log_name(name, n);
    res = f_open(&file, name, FA_CREATE_ALWAYS | FA_WRITE); // a reused file is emptied first
    if (res != FR_OK) {
        return res;
    }
    res = f_expand(&file, (FSIZE_t) LOG_SECTORS * SECTOR, 1); // 1: allocate now, in one piece
    if (res == FR_OK) {
        // clust2sect() in ff.c: data clusters are numbered from 2, from the volume's data base
        region = fs.database + (file.obj.sclust - 2u) * fs.csize;
    }
    const FRESULT closed = f_close(&file);
    if (res != FR_OK) {
        return res;
    }
    if (closed != FR_OK) {
        return closed;
    }
    // Erased, the end of the records is plain to see, and old data never reads as new
    if (!sdcard_erase(region, region + LOG_SECTORS - 1u)) {
        return FR_DISK_ERR;
    }
    st.file = n;
    return FR_OK;
}

void sdlog_init(void) {
    const uint32_t start = HAL_GetTick();
    const FRESULT res = setup();
    st.fresult = (uint8_t) res;
    st.state = res == FR_OK ? SDLOG_RECORDING : SDLOG_OFF;
    st.setup_ms = HAL_GetTick() - start;
}

void sdlog_write(const void *data, uint32_t len) {
    if (st.state != SDLOG_RECORDING) {
        return;
    }
    if (RING_BYTES - (head - tail) < len) {
        st.dropped++;
        return;
    }
    const uint32_t at = head % RING_BYTES;
    const uint32_t first = len < RING_BYTES - at ? len : RING_BYTES - at;
    memcpy(&ring[at], data, first);
    memcpy(ring, (const uint8_t *) data + first, len - first);
    head += len;
}

// Zeros to the end of the sector, so a session's last records go out now rather than
// with the next session's first. The decoder skips the zeros.
static void pad_to_sector(void) {
    const uint32_t partial = head % SECTOR;
    if (partial == 0) {
        return;
    }
    const uint32_t pad = SECTOR - partial;
    if (RING_BYTES - (head - tail) < pad) {
        return; // full: the next session's records will complete the sector
    }
    memset(&ring[head % RING_BYTES], 0, pad); // a sector never wraps: RING_BYTES is whole sectors
    head += pad;
}

static uint32_t min_u32(uint32_t a, uint32_t b) {
    return a < b ? a : b;
}

void sdlog_poll(uint8_t armed) {
    if (st.state != SDLOG_RECORDING) {
        return;
    }
    if (was_armed && !armed) {
        pad_to_sector();
    }
    was_armed = armed;

    if (inflight != 0) {
        const enum sdcard_io io = sdcard_poll();
        if (io == SDCARD_BUSY) {
            return; // try again next cycle; the ring takes the records meanwhile
        }
        if (io == SDCARD_FAILED) {
            st.state = SDLOG_FAILED;
            return;
        }
        tail += inflight;
        next += inflight / SECTOR;
        st.written = tail;
        inflight = 0;
    }

    // Armed, wait for a whole batch; disarmed, whatever is left goes out at once
    uint32_t n = (head - tail) / SECTOR;
    if (n == 0 || (armed && n < BATCH_SECTORS)) {
        return;
    }
    const uint32_t at = (tail % RING_BYTES) / SECTOR;
    n = min_u32(n, RING_SECTORS - at); // one transfer reads one stretch of the ring
    n = min_u32(n, MAX_SECTORS);
    n = min_u32(n, LOG_SECTORS - next);
    if (n == 0) {
        st.state = SDLOG_FULL;
        return;
    }
    if (!sdcard_write_start(region + next, &ring[at * SECTOR], n)) {
        st.state = SDLOG_FAILED;
        return;
    }
    inflight = n * SECTOR;
}

const struct sdlog_status *sdlog_status(void) {
    return &st;
}
