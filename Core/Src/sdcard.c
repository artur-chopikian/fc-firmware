#include "sdcard.h"

#include <stdio.h>
#include "main.h"
#include "sdmmc.h"
#include "ff.h"
#include "diskio.h"

// Up to this long per transfer, and for the card to finish programming after a write.
// ArduPilot's STM32_SDC_SDMMC_WRITE_TIMEOUT, on this same board.
#define TRANSFER_TIMEOUT_MS 1000u

static DSTATUS status = STA_NOINIT;

// The same settings as MX_SDMMC1_SD_Init() in sdmmc.c, which cannot be called: on any
// failure it ends in Error_Handler(), which hangs. Keep the two in step with the .ioc.
static int card_init(void) {
    hsd1.Instance = SDMMC1;
    hsd1.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
    hsd1.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_DISABLE;
    hsd1.Init.BusWide = SDMMC_BUS_WIDE_4B;
    // Polled transfers feed the FIFO from the CPU. Flow control stops the clock while an
    // interrupt holds the CPU, instead of ending the transfer in an underrun.
    hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
    hsd1.Init.ClockDiv = 2; // 80 MHz / (2 * 2) = 20 MHz, under the 25 MHz of default speed
    return HAL_SD_Init(&hsd1) == HAL_OK;
}

// After a write the card stays busy while it programs its flash
static int wait_ready(void) {
    const uint32_t start = HAL_GetTick();
    while (HAL_SD_GetCardState(&hsd1) != HAL_SD_CARD_TRANSFER) {
        if (HAL_GetTick() - start >= TRANSFER_TIMEOUT_MS) {
            return 0;
        }
    }
    return 1;
}

// --- FatFs disk interface (diskio.h). One drive, so pdrv is always 0.

DSTATUS disk_initialize(BYTE pdrv) {
    if (pdrv != 0) {
        return STA_NOINIT;
    }
    status = card_init() ? 0 : STA_NOINIT;
    return status;
}

DSTATUS disk_status(BYTE pdrv) {
    return pdrv == 0 ? status : STA_NOINIT;
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count) {
    if (pdrv != 0 || count == 0) {
        return RES_PARERR;
    }
    if (status & STA_NOINIT) {
        return RES_NOTRDY;
    }
    if (HAL_SD_ReadBlocks(&hsd1, buff, sector, count, TRANSFER_TIMEOUT_MS) != HAL_OK) {
        return RES_ERROR;
    }
    return wait_ready() ? RES_OK : RES_ERROR;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count) {
    if (pdrv != 0 || count == 0) {
        return RES_PARERR;
    }
    if (status & STA_NOINIT) {
        return RES_NOTRDY;
    }
    // HAL only reads from the buffer; its prototype just lacks the const
    if (HAL_SD_WriteBlocks(&hsd1, (uint8_t *) buff, sector, count, TRANSFER_TIMEOUT_MS) != HAL_OK) {
        return RES_ERROR;
    }
    return wait_ready() ? RES_OK : RES_ERROR;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff) {
    if (pdrv != 0) {
        return RES_PARERR;
    }
    if (status & STA_NOINIT) {
        return RES_NOTRDY;
    }
    switch (cmd) {
    case CTRL_SYNC: // every write already waited for the card
        return RES_OK;
    case GET_SECTOR_COUNT: {
        HAL_SD_CardInfoTypeDef info;
        HAL_SD_GetCardInfo(&hsd1, &info);
        *(DWORD *) buff = info.LogBlockNbr;
        return RES_OK;
    }
    case GET_SECTOR_SIZE:
        *(WORD *) buff = 512;
        return RES_OK;
    case GET_BLOCK_SIZE: // erase block in sectors; unknown, and only f_mkfs asks
        *(DWORD *) buff = 1;
        return RES_OK;
    default:
        return RES_PARERR;
    }
}

// --- The boot-time test

// The SD status carries the speed class as a code, not as the number on the label
static unsigned speed_class(uint8_t code) {
    static const uint8_t classes[] = {0, 2, 4, 6, 10};
    return code < sizeof classes ? classes[code] : 0;
}

// What the card says about itself, and the clock and bus width SDMMC1 really runs at
static int describe_card(char *text, size_t size) {
    HAL_SD_CardInfoTypeDef info;
    HAL_SD_CardStatusTypeDef card;
    HAL_SD_GetCardInfo(&hsd1, &info);
    if (HAL_SD_GetCardStatus(&hsd1, &card) != HAL_OK) {
        return -1;
    }
    const uint32_t clkdiv = SDMMC1->CLKCR & SDMMC_CLKCR_CLKDIV;
    const uint32_t kernel_hz = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SDMMC);
    const int wide = (SDMMC1->CLKCR & SDMMC_CLKCR_WIDBUS) == SDMMC_BUS_WIDE_4B;
    const uint32_t mib = (uint32_t) ((uint64_t) info.LogBlockNbr * info.LogBlockSize >> 20);

    return snprintf(text, size,
                    "fc-firmware SD card test\r\n"
                    "type     %s\r\n"
                    "blocks   %lu x %lu B = %lu MiB\r\n"
                    "speed    class %u, UHS U%u, video V%u\r\n"
                    "bus      %u-bit, kernel %lu Hz, CLKDIV %lu\r\n"
                    "written  %lu ms after boot\r\n",
                    info.CardType == CARD_SDHC_SDXC ? "SDHC/SDXC" : "SDSC",
                    info.LogBlockNbr, info.LogBlockSize, mib,
                    speed_class(card.SpeedClass), card.UhsSpeedGrade, card.VideoSpeedClass,
                    wide ? 4u : 1u, kernel_hz, clkdiv,
                    HAL_GetTick());
}

uint8_t sdcard_write_test(void) {
    static FATFS fs;
    static FIL file; // ~550 B with its sector buffer, too big for the stack
    static char text[256];

    FRESULT res = f_mount(&fs, "", 1); // 1: mount now, so a missing card shows here
    if (res != FR_OK) {
        return res;
    }
    const int len = describe_card(text, sizeof text);
    if (len < 0 || len >= (int) sizeof text) {
        return FR_DISK_ERR;
    }
    res = f_open(&file, "FCTEST.TXT", FA_CREATE_ALWAYS | FA_WRITE);
    if (res != FR_OK) {
        return res;
    }
    UINT written = 0;
    res = f_write(&file, text, (UINT) len, &written);
    if (res == FR_OK && written != (UINT) len) {
        res = FR_DENIED; // a short write is a full volume, which f_write reports as FR_OK
    }
    const FRESULT closed = f_close(&file); // close even after a failed write
    return res != FR_OK ? res : closed;
}
