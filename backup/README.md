# ArduPilot backup

The flight controller as it was on **2026-09-25**, before our own firmware replaced ArduPilot: Matek H743-Mini
running ArduCopter **4.7.1** (commit `dbe79216`).

| Folder          | Contents                                                                         |
|-----------------|----------------------------------------------------------------------------------|
| `firmware/`     | official ArduCopter 4.7.1 build for MatekH743, the same commit the FC was running |
| `params/`       | all 1283 parameters read live from the FC, calibrations included                 |
| `logs/`         | the 13 dataflash logs from the SD card, with `SHA256SUMS`, verified against a fresh MAVFTP read |
| `sd/`           | everything else on the SD card and the FC's virtual file system, read over MAVFTP; `sd/listing.txt` is the full listing |
| `dfu/`          | 2 MB flash dump and option bytes, read through ST's ROM bootloader over USB DFU  |
| `configurator/` | ArduPilot Methodic Configurator vehicle folder — **history only, outdated**      |
| `tools/`        | the scripts that read `params/` (`fc_dump.py`) and `sd/` (`sd_list.py`, `sd_get.py`), and `flash_map.py`, which draws a flash dump |

## Restore the board

Not yet tested end to end on this board.

1. Hold BOOT, plug in USB, flash `firmware/arducopter_with_bl.hex` over DFU:
   `STM32_Programmer_CLI -c port=usb1 -w firmware/arducopter_with_bl.hex -v -rst`
2. Load **`params/fc-params-2026-09-25.params`** in QGroundControl (Parameters → Tools → Load from file),
   then reboot. The `.param` file is the same values in Mission Planner format.
3. Redo the accelerometer calibration if the board was moved in the frame since.

## The flash dumps

All 2 MB of internal flash, read twice by independent paths:

| File                           | Read by                                | sha256              |
|--------------------------------|----------------------------------------|---------------------|
| `dfu/flash-2026-09-25.bin`     | ST's ROM bootloader, USB DFU — **newer** | `a78e5cc1…08264b2` |
| `sd/@SYS/flash.bin`            | ArduPilot itself, over MAVFTP          | `eb8269f8…f0f9bb`   |

The first `0x1C0000` bytes — bootloader and firmware — are identical in both. They differ only in 1056
contiguous bytes at `0x081DBB20`–`0x081DBF3F`, erased in the older dump: parameter records ArduPilot appended to
its log-structured storage on the boots between the two reads.

Regions, checked against the official build:

| Region                    | Contents                                                                  |
|---------------------------|---------------------------------------------------------------------------|
| `0x08000000`, sector 0    | the installed bootloader, 19764 bytes — **older than, and different from, the one in the 4.7.1 hex**; this dump is its only copy |
| `0x08020000`              | ArduCopter 4.7.1 — byte-identical to `firmware/arducopter.apj`            |
| `0x081C0000`, sectors 14–15 | parameter storage                                                       |

To put the board back exactly as it was, bootloader and parameters included, flash the DFU dump instead of the
hex: `STM32_Programmer_CLI -c port=usb1 -w dfu/flash-2026-09-25.bin 0x08000000 -v -rst`

`dfu/option-bytes.txt`: RDP level 0 (no readout protection), no write protection on any sector,
`BOOT_ADD0 = 0x08000000`, `BOOT_ADD1 = 0x1FF00000` (system ROM), watchdog under software control.

## Files

- `params/*.params` is QGroundControl's format; `params/*.param` is `NAME,value` for Mission Planner and the
  Methodic Configurator.
- Log `log_N` is on-board log id `N+1`: `APM/LOGS/000000NN.BIN` on the SD card, with the id zero-padded to 8 digits.
- `log_10` has the longest steady hover (21 s) and raw primary gyro at 2 kHz; everything else there is 10 Hz.
- `log_11` (a ground arm) and `log_12` (a 50 s hover) were recorded with `LOG_BITMASK = 3020507` for replay
  data: RATE, PID and IMU at 400 Hz, raw gyro and accel of both IMUs at full rate. `params/` holds the normal
  `145374`.
- `sd/@SYS/storage.bin` is the 32 KB parameter storage; `sd/APM/STRG_BAK/` holds ArduPilot's copy of it from
  each of the last 77 boots.
- `sd/@ROMFS/` is what the firmware carries inside it: the 4.7.1 bootloader, OSD fonts, `hwdef.dat`.
- `sd/APM/Scripts/VTOL-quicktune.lua` is the QuickTune script that was installed.
- `configurator/` is the tuning state of 2026-09-23. The FC changed since: `ATC_RAT_RLL_P` and `ATC_RAT_RLL_I`
  0.135 → 0.09, `INS_HNTCH_FREQ` 270 → 370, `INS_HNTCH_REF` 0.2 → 0.23. Never restore from it — use `params/`.
