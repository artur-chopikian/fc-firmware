#include "usb_tx.h"

#include <string.h>

#include "usbd_cdc_if.h"

// 8 KB survives ~130 ms of a silent host at the 64 kB/s the blackbox will produce.
// A power of two so the wrap is a mask, not a division.
#define RING_SIZE 8192u
#define RING_MASK (RING_SIZE - 1u)

// One transfer at a time. The stack splits this into 64-byte packets itself and
// appends a zero-length packet when the length divides evenly, so any size is safe.
#define CHUNK 512u

static uint8_t ring[RING_SIZE];
static volatile uint32_t head; // written by the producer only
static volatile uint32_t tail; // written by the flusher only
static uint32_t dropped;

static uint8_t staging[CHUNK]; // handed to USB; the loop must not touch it while busy
static volatile uint8_t tx_busy;

void usb_tx_write(const uint8_t *data, uint16_t len) {
    const uint32_t used = head - tail;
    if (len > RING_SIZE - used) {
        dropped += len;
        return;
    }

    for (uint16_t i = 0; i < len; i++) {
        ring[(head + i) & RING_MASK] = data[i];
    }
    head += len; // published only once the bytes are in place
}

void usb_tx_flush(void) {
    // A transfer belongs to the USB stack until it says otherwise. No timeout here:
    // a host that is enumerated but has not opened the port leaves a transfer pending
    // indefinitely, which is normal, and reclaiming the buffer on a timer would let
    // the loop overwrite bytes the stack is still going to send.
    if (tx_busy) {
        return;
    }

    uint32_t used = head - tail;
    if (used == 0) {
        return;
    }
    if (used > CHUNK) {
        used = CHUNK;
    }

    const uint32_t start = tail & RING_MASK;
    const uint32_t first = (start + used > RING_SIZE) ? RING_SIZE - start : used;
    memcpy(staging, &ring[start], first);
    if (first < used) {
        memcpy(staging + first, ring, used - first); // the part past the wrap
    }

    // Raised before the call, not after: the completion interrupt can fire inside
    // CDC_Transmit_FS, and setting the flag afterwards would overwrite its clear.
    tx_busy = 1;
    if (CDC_Transmit_FS(staging, (uint16_t) used) != USBD_OK) {
        tx_busy = 0; // nothing started, so the bytes stay in the ring for the next try
        return;
    }
    tail += used;
}

uint32_t usb_tx_dropped(void) {
    return dropped;
}

void usb_tx_complete(void) {
    tx_busy = 0;
}

void usb_tx_reset(void) {
    tx_busy = 0; // the stack clears its own TxState immediately after calling us
}
