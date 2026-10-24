#include "sdlog.h"

#include <stdio.h>
#include <string.h>
#include "main.h"
#include "ff.h"
#include "sdcard.h"
#include "blackbox.h"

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

static FILINFO info; // holds a 256-byte long name

static FRESULT newest_log(uint16_t *newest) {
    static DIR dir;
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

// One sector of a log into the ring, which is free until logging starts or in storage mode
static FRESULT read_sector(FIL *file, uint32_t sector, int *erased) {
    UINT got = 0;
    FRESULT res = f_lseek(file, (FSIZE_t) sector * SECTOR);
    if (res == FR_OK) {
        res = f_read(file, ring, SECTOR, &got);
    }
    if (res == FR_OK && got != SECTOR) {
        res = FR_DISK_ERR;
    }
    if (res != FR_OK) {
        return res;
    }
    // All 0x00 or all 0xFF, whichever the card erases to
    *erased = ring[0] == 0x00 || ring[0] == 0xFF;
    for (uint32_t i = 1; i < SECTOR && *erased; i++) {
        *erased = ring[i] == ring[0];
    }
    return FR_OK;
}

// Whether a log has records: the loop always starts at the file's first byte, so that is
// where the first record is. Anything else - erased, or the old data of a setup cut short
// by a power loss before the erase - is a file to make again, not a log to keep.
static int holds_records(uint16_t n) {
    static FIL file;
    char name[13];
    UINT got = 0;
    log_name(name, n);
    if (f_open(&file, name, FA_READ) != FR_OK) {
        return 0;
    }
    const FRESULT res = f_read(&file, ring, SECTOR, &got);
    f_close(&file);
    return res == FR_OK && got == SECTOR && blackbox_is_record(ring);
}

// A finished log is cut to its records: copying 128 MB of erased card over USB would take
// minutes. The records never hold an erased sector - a session's last one is padded, not
// left empty - so the first erased sector is found by bisection, in ~18 reads.
static FRESULT trim(uint16_t n) {
    static FIL file;
    char name[13];
    log_name(name, n);
    FRESULT res = f_open(&file, name, FA_READ | FA_WRITE);
    if (res != FR_OK) {
        return res;
    }
    const uint32_t sectors = (uint32_t) (f_size(&file) / SECTOR);
    uint32_t lo = 0, hi = sectors; // sectors before lo hold records, from hi on are erased
    while (lo < hi && res == FR_OK) {
        const uint32_t mid = lo + (hi - lo) / 2u;
        int erased = 0;
        res = read_sector(&file, mid, &erased);
        if (erased) {
            hi = mid;
        } else {
            lo = mid + 1u;
        }
    }
    if (res == FR_OK && lo < sectors) { // already trimmed: the last sector holds records
        res = f_lseek(&file, (FSIZE_t) lo * SECTOR);
        if (res == FR_OK) {
            res = f_truncate(&file);
        }
    }
    const FRESULT closed = f_close(&file);
    return res != FR_OK ? res : closed;
}

// From log n down: cut the ones with records, delete the ones without. A log is cut at the
// boot after it was written, so this stops at the first one that is already smaller - only
// the last few can still be full size.
static FRESULT trim_finished(uint16_t n) {
    for (; n > 0; n--) {
        char name[13];
        log_name(name, n);
        FRESULT res = f_stat(name, &info);
        if (res == FR_NO_FILE) {
            break; // deleted on the Mac; anything older was dealt with before
        }
        if (res == FR_OK && info.fsize != (FSIZE_t) LOG_SECTORS * SECTOR) {
            break;
        }
        if (res == FR_OK) {
            res = holds_records(n) ? trim(n) : f_unlink(name);
        }
        if (res != FR_OK) {
            return res;
        }
    }
    return FR_OK;
}

static FATFS fs;

static FRESULT setup(void) {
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
    // A newest log without records is made again; one with records is the last power-up's,
    // and a new one goes beside it. Either way, older ones are cut before the new region is
    // taken.
    const int reuse = n != 0 && !holds_records(n);
    res = trim_finished(reuse ? n - 1u : n);
    if (res != FR_OK) {
        return res;
    }
    if (!reuse) {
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

uint8_t sdlog_prepare_for_host(void) {
    FRESULT res = f_mount(&fs, "", 1);
    uint16_t n = 0;
    if (res == FR_OK) {
        res = newest_log(&n);
    }
    if (res == FR_OK) {
        res = trim_finished(n); // this power-up's file goes too if it was never armed
    }
    f_mount(NULL, "", 0); // the card belongs to the host from here
    return (uint8_t) res;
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

int sdlog_idle(void) {
    return st.state != SDLOG_RECORDING || (inflight == 0 && head == tail);
}

const struct sdlog_status *sdlog_status(void) {
    return &st;
}
