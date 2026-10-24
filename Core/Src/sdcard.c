#include "sdcard.h"

#include "main.h"
#include "sdmmc.h"
#include "ff.h"
#include "diskio.h"

// Up to this long per transfer, and for the card to finish programming after a write.
// ArduPilot's STM32_SDC_SDMMC_WRITE_TIMEOUT, on this same board.
#define TRANSFER_TIMEOUT_MS 1000u

static DSTATUS status = STA_NOINIT;

static volatile uint8_t dma_done;   // set by the interrupt when a write has reached the card
static volatile uint8_t dma_failed; // set by the interrupt on any transfer error
static uint8_t writing;             // a write was started and its end not yet seen
static uint8_t failed;
static uint32_t done_ms;            // when the last write reached the card
static volatile uint32_t irq_max_cycles;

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
    if (HAL_SD_Init(&hsd1) != HAL_OK) {
        return 0;
    }
    // Only DMA writes use it. Lowest of ours: under the gyro (1), CRSF (2) and USB (3).
    HAL_NVIC_SetPriority(SDMMC1_IRQn, 4, 0);
    HAL_NVIC_EnableIRQ(SDMMC1_IRQn);
    return 1;
}

// After a write or an erase the card stays busy while it programs its flash
static int wait_ready(uint32_t timeout_ms) {
    const uint32_t start = HAL_GetTick();
    while (HAL_SD_GetCardState(&hsd1) != HAL_SD_CARD_TRANSFER) {
        if (HAL_GetTick() - start >= timeout_ms) {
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
    return wait_ready(TRANSFER_TIMEOUT_MS) ? RES_OK : RES_ERROR;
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
    return wait_ready(TRANSFER_TIMEOUT_MS) ? RES_OK : RES_ERROR;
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

// --- Erase, at boot

int sdcard_erase(uint32_t first, uint32_t last) {
    if ((status & STA_NOINIT) || HAL_SD_Erase(&hsd1, first, last) != HAL_OK) {
        return 0;
    }
    return wait_ready(SDMMC_MAXERASETIMEOUT); // HAL's own bound for an erase, 63 s
}

// --- DMA writes, from the loop

int sdcard_write_start(uint32_t sector, const uint8_t *data, uint32_t count) {
    if (failed || writing) {
        return 0;
    }
    dma_done = 0;
    // As for disk_write: HAL only reads from the buffer
    if (HAL_SD_WriteBlocks_DMA(&hsd1, (uint8_t *) data, sector, count) != HAL_OK) {
        failed = 1;
        return 0;
    }
    writing = 1;
    return 1;
}

enum sdcard_io sdcard_poll(void) {
    if (dma_failed) {
        failed = 1;
    }
    if (failed) {
        return SDCARD_FAILED;
    }
    if (writing) {
        if (!dma_done) {
            return SDCARD_BUSY;
        }
        writing = 0;
        done_ms = HAL_GetTick();
    }
    // The data is in the card's buffer; it accepts the next write once it has programmed it
    if (HAL_SD_GetCardState(&hsd1) == HAL_SD_CARD_TRANSFER) {
        return SDCARD_IDLE;
    }
    if (HAL_GetTick() - done_ms >= TRANSFER_TIMEOUT_MS) {
        failed = 1;
        return SDCARD_FAILED;
    }
    return SDCARD_BUSY;
}

uint32_t sdcard_irq_max_us(void) {
    return irq_max_cycles / (SystemCoreClock / 1000000u);
}

// Enabled in card_init(), not in CubeMX: tick it there and this becomes a duplicate.
// Timed because it preempts the loop: at the end of a multi-block write HAL sends
// CMD12 from here and waits for the card's answer.
void SDMMC1_IRQHandler(void) {
    const uint32_t start = DWT->CYCCNT;
    HAL_SD_IRQHandler(&hsd1);
    const uint32_t cycles = DWT->CYCCNT - start;
    if (cycles > irq_max_cycles) {
        irq_max_cycles = cycles;
    }
}

void HAL_SD_TxCpltCallback(SD_HandleTypeDef *hsd) {
    (void) hsd;
    dma_done = 1;
}

void HAL_SD_ErrorCallback(SD_HandleTypeDef *hsd) {
    (void) hsd;
    dma_failed = 1;
}
