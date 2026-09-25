# ArduPilot backup

The flight controller as it was on **2026-09-25**, before our own firmware replaced ArduPilot: Matek H743-Mini
running ArduCopter **4.7.1** (commit `dbe79216`).

| Folder          | Contents                                                                         |
|-----------------|----------------------------------------------------------------------------------|
| `firmware/`     | official ArduCopter 4.7.1 build for MatekH743, the same commit the FC was running |
| `params/`       | all 1283 parameters read live from the FC, calibrations included                 |
| `logs/`         | the 11 dataflash logs from the SD card, with `SHA256SUMS`, verified against a fresh MAVFTP read |
| `sd/`           | everything else on the SD card and the FC's virtual file system, read over MAVFTP; `sd/listing.txt` is the full listing |
| `configurator/` | ArduPilot Methodic Configurator vehicle folder — **history only, outdated**      |
| `tools/`        | the scripts that read `params/` (`fc_dump.py`) and `sd/` (`sd_list.py`, `sd_get.py`) |

## Restore the board

Not yet tested end to end on this board.

1. Hold BOOT, plug in USB, flash `firmware/arducopter_with_bl.hex` over DFU:
   `STM32_Programmer_CLI -c port=usb1 -w firmware/arducopter_with_bl.hex -v -rst`
2. Load **`params/fc-params-2026-09-25.params`** in QGroundControl (Parameters → Tools → Load from file),
   then reboot. The `.param` file is the same values in Mission Planner format.
3. Redo the accelerometer calibration if the board was moved in the frame since.

## The flash dump

`sd/@SYS/flash.bin` is all 2 MB of internal flash, read by ArduPilot itself
(sha256 `eb8269f8…f0f9bb`). Checked against the official build:

| Region                    | Contents                                                                  |
|---------------------------|---------------------------------------------------------------------------|
| `0x08000000`, sector 0    | the installed bootloader, 19764 bytes — **older than, and different from, the one in the 4.7.1 hex**; this dump is its only copy |
| `0x08020000`              | ArduCopter 4.7.1 — byte-identical to `firmware/arducopter.apj`            |
| `0x081C0000`, sectors 14–15 | parameter storage                                                       |

To put the board back exactly as it was, bootloader included, flash the dump instead of the hex:
`STM32_Programmer_CLI -c port=usb1 -w sd/@SYS/flash.bin 0x08000000 -v -rst`

## Files

- `params/*.params` is QGroundControl's format; `params/*.param` is `NAME,value` for Mission Planner and the
  Methodic Configurator.
- Log `log_N` is on-board log id `N+1`, `APM/LOGS/0000000{N+1}.BIN` on the SD card.
- `sd/@SYS/storage.bin` is the 32 KB parameter storage; `sd/APM/STRG_BAK/` holds ArduPilot's copy of it from
  each of the last 77 boots.
- `sd/@ROMFS/` is what the firmware carries inside it: the 4.7.1 bootloader, OSD fonts, `hwdef.dat`.
- `sd/APM/Scripts/VTOL-quicktune.lua` is the QuickTune script that was installed.
- `configurator/` is the tuning state of 2026-09-23. The FC changed since: `ATC_RAT_RLL_P` and `ATC_RAT_RLL_I`
  0.135 → 0.09, `INS_HNTCH_FREQ` 270 → 370, `INS_HNTCH_REF` 0.2 → 0.23. Never restore from it — use `params/`.
