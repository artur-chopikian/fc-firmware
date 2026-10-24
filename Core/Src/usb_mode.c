#include "usb_mode.h"

#include <string.h>
#include "main.h"
#include "usb_device.h"
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_msc.h"
#include "diskio.h"
#include "sdlog.h"

#define STORAGE_MAGIC 0x4D534321u // "MSC!"
// A product ID of its own, so the Mac does not mistake the drive for the serial port it
// saw under the same IDs. ST's vendor ID, as in usbd_desc.c.
#define STORAGE_PID 22314u

extern USBD_HandleTypeDef hUsbDeviceFS;               // usb_device.c
extern uint8_t USBD_FS_DeviceDesc[USB_LEN_DEV_DESC];  // usbd_desc.c
extern uint8_t USBD_StrDesc[USBD_MAX_STR_DESC_SIZ];   // usbd_desc.c

// Not zeroed by the startup code, so it survives the reset that reads it
static uint32_t storage_flag __attribute__((section(".noinit")));
static volatile uint8_t requested;

// --- Serial side

void usb_mode_on_serial_rx(const uint8_t *buf, uint32_t len) {
    static const char cmd[] = "msc";
    for (uint32_t i = 0; i + sizeof cmd - 1 <= len; i++) {
        if (memcmp(&buf[i], cmd, sizeof cmd - 1) == 0) {
            requested = 1;
            return;
        }
    }
}

uint8_t usb_mode_storage_requested(void) {
    return requested;
}

void usb_mode_cancel_request(void) {
    requested = 0;
}

void usb_mode_reboot_into_storage(void) {
    storage_flag = STORAGE_MAGIC;
    __DSB(); // the flag is in RAM before the reset starts
    NVIC_SystemReset();
}

uint8_t usb_mode_take_storage_flag(void) {
    const uint8_t storage = storage_flag == STORAGE_MAGIC;
    storage_flag = 0;
    return storage;
}

// --- Storage side: the card's sectors, through the same disk functions FatFs uses

static int8_t storage_init(uint8_t lun) {
    (void) lun;
    return 0;
}

static int8_t storage_capacity(uint8_t lun, uint32_t *block_num, uint16_t *block_size) {
    (void) lun;
    DWORD sectors = 0;
    if (disk_ioctl(0, GET_SECTOR_COUNT, &sectors) != RES_OK) {
        return -1;
    }
    *block_num = sectors;
    *block_size = 512;
    return 0;
}

static int8_t storage_ready(uint8_t lun) {
    (void) lun;
    return disk_status(0) == 0 ? 0 : -1;
}

static int8_t storage_write_protected(uint8_t lun) {
    (void) lun;
    return 0; // the Mac may delete logs
}

// Called from the USB interrupt; polled transfers are fine here, nothing else runs
static int8_t storage_read(uint8_t lun, uint8_t *buf, uint32_t blk_addr, uint16_t blk_len) {
    (void) lun;
    return disk_read(0, buf, blk_addr, blk_len) == RES_OK ? 0 : -1;
}

static int8_t storage_write(uint8_t lun, uint8_t *buf, uint32_t blk_addr, uint16_t blk_len) {
    (void) lun;
    return disk_write(0, buf, blk_addr, blk_len) == RES_OK ? 0 : -1;
}

static int8_t storage_max_lun(void) {
    return 0;
}

// SCSI INQUIRY answer, the layout of usbd_msc_storage_template.c
static int8_t inquiry[STANDARD_INQUIRY_DATA_LEN] = {
    0x00, 0x80, 0x02, 0x02, (STANDARD_INQUIRY_DATA_LEN - 5), 0x00, 0x00, 0x00,
    'f', 'c', '-', 'f', 'w', ' ', ' ', ' ',                                         // vendor, 8
    'S', 'D', ' ', 'c', 'a', 'r', 'd', ' ', ' ', ' ', ' ', ' ', ' ', ' ', ' ', ' ', // product, 16
    '1', '.', '0', '0',                                                             // revision, 4
};

static USBD_StorageTypeDef storage = {
    storage_init, storage_capacity, storage_ready, storage_write_protected,
    storage_read, storage_write, storage_max_lun, inquiry,
};

// The serial port's descriptor declares CDC for the whole device; a drive declares its
// class per interface instead, so those three bytes are zero.
static uint8_t *storage_device_descriptor(USBD_SpeedTypeDef speed, uint16_t *length) {
    (void) speed;
    static __ALIGN_BEGIN uint8_t desc[USB_LEN_DEV_DESC] __ALIGN_END;
    memcpy(desc, USBD_FS_DeviceDesc, sizeof desc);
    desc[4] = 0x00; // bDeviceClass
    desc[5] = 0x00; // bDeviceSubClass
    desc[6] = 0x00; // bDeviceProtocol
    desc[10] = LOBYTE(STORAGE_PID);
    desc[11] = HIBYTE(STORAGE_PID);
    *length = sizeof desc;
    return desc;
}

static uint8_t *storage_product(USBD_SpeedTypeDef speed, uint16_t *length) {
    (void) speed;
    USBD_GetString((uint8_t *) "fc-firmware SD card", USBD_StrDesc, length);
    return USBD_StrDesc;
}

void usb_mode_run_storage(void) {
    sdlog_prepare_for_host(); // so the Mac copies records, not 128 MB of erased card

    static USBD_DescriptorsTypeDef desc;
    desc = FS_Desc;
    desc.GetDeviceDescriptor = storage_device_descriptor;
    desc.GetProductStrDescriptor = storage_product;

    USBD_Init(&hUsbDeviceFS, &desc, DEVICE_FS);
    USBD_RegisterClass(&hUsbDeviceFS, &USBD_MSC);
    USBD_MSC_RegisterStorage(&hUsbDeviceFS, &storage);
    USBD_Start(&hUsbDeviceFS);

    // A slow blink tells this mode from the normal 4 Hz one
    for (;;) {
        HAL_GPIO_TogglePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
        HAL_Delay(1000);
    }
}
