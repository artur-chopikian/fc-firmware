#ifndef USB_MODE_H
#define USB_MODE_H

#include <stdint.h>

// The USB port comes up one of two ways.
// - Serial (normal): CDC, telemetry and the blackbox stream; the aircraft runs.
// - Storage: the SD card as a USB drive, for copying logs off. No control loop, no motors,
//   no watchdog - nothing that can arm. The firmware writes nothing to the card itself
//   while the Mac owns it.
//
// Storage is entered only by a command from the host (`make sd` sends "msc") followed by
// a reset, and is left by the next reset or power cycle: the flag that selects it is used
// once.

// From the CDC receive callback, in the USB interrupt: looks for the command.
void usb_mode_on_serial_rx(const uint8_t *buf, uint32_t len);

// The host asked for storage mode, and the request is still pending.
uint8_t usb_mode_storage_requested(void);
void usb_mode_cancel_request(void);

// Sets the one-shot flag and resets the MCU. Does not return.
void usb_mode_reboot_into_storage(void);

// At boot: whether this start is the storage one. Clears the flag.
uint8_t usb_mode_take_storage_flag(void);

// Storage mode's whole life: tidies the newest log, brings USB up as a drive, blinks the
// LED slowly. Does not return.
void usb_mode_run_storage(void);

#endif
