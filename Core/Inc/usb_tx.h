#ifndef USB_TX_H
#define USB_TX_H

#include <stdint.h>

// Buffered output to the USB virtual serial port.
//
// CDC_Transmit_FS() only hands the USB stack a *pointer*: the bytes are read later,
// from the OTG_FS interrupt, as the host polls. Passing it a buffer the loop then
// rewrites is a data race, and calling it twice in a row silently drops the second
// call. This module owns one buffer the USB stack may read, and a ring the loop
// writes into, so neither ever touches the other's memory.

// Queues a message. Never blocks. All of it goes in or none of it does: a record
// split by an overflow is worse than a missing one. Dropped bytes are counted.
void usb_tx_write(const uint8_t *data, uint16_t len);

// Hands the next chunk to USB if the previous one is done. Call from the loop.
void usb_tx_flush(void);

// Bytes thrown away because the ring was full while the host was not reading.
uint32_t usb_tx_dropped(void);

// Called from the USB interrupt when a transfer completes. Not for the loop.
void usb_tx_complete(void);

// Called when the host (re)configures the device, which aborts any transfer in
// flight. The only other way the staging buffer is ever released.
void usb_tx_reset(void);

#endif
