# fc-firmware

Flight controller firmware written from scratch, in C, for one 3" FPV quad on a Matek H743-Mini (STM32H743).

The quad flew fine on ArduPilot. I wiped ArduPilot off the board to learn how a flight controller actually works,
from the clock tree and the SPI bus up to the PID loop. Every part was written by hand: reading the IMU, filtering
the gyro, estimating attitude, the rate and angle controllers, the mixer, motor output, the radio link, arming and
failsafe, and a blackbox logger. Each part was checked on the bench before the props went on. ArduPilot's saved
parameters and logs ([`backup/`](backup/)) were the reference to compare against at each step.

**Status:** it flies. It hovers indoors in angle (self-levelling) mode and has flown short hops in acro.
Tuning is done from blackbox logs recorded on the SD card.

## What it does

- **2 kHz control loop.** A timer interrupt reads the ICM42688-P gyro and accelerometer over SPI. The main loop
  then runs one control cycle per sample.
- **Gyro filtering.** A notch filter follows motor noise, centred on √throttle (≈390 Hz at hover), then a ~100 Hz
  low-pass.
- **Attitude estimate.** A complementary filter combines gyro and accelerometer. It was checked by replaying
  ArduPilot's own flight logs through it and scoring the result against ArduPilot's estimate (`make replay`).
- **Control.** In angle mode, stick angle → rate setpoint. A rate PID runs on each axis, with D on the gyro
  through its own filter. Then a quad-X mixer and 250 Hz PWM to a 4-in-1 ESC.
- **Radio.** ExpressLRS receiver over CRSF (420 kbaud, parsed in the UART interrupt), with battery voltage sent
  back to the transmitter as telemetry.
- **Safety:**
  - arming needs throttle low, a live link, the arm switch, a finished gyro calibration and a level attitude;
  - gyro calibration only accepts samples taken while the quad is still;
  - disarming is unconditional;
  - if the link is lost for 0.5 s the motors stop. This check runs in the control loop, not the UART handler,
    so a stalled parser still stops the motors;
  - an independent watchdog resets a hung loop.
- **Blackbox.** 64-byte records at 2 kHz go to the SD card through FatFs, one file per power-up. They hold raw and
  filtered gyro, setpoints, each P/I/D term, motor outputs, attitude and battery voltage. One command (`make logs`)
  restarts the board as a USB drive, copies new logs and ejects the card.
  [`tools/blackbox_decode.py`](tools/blackbox_decode.py) turns a log into CSV.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/architecture-dark.svg">
  <img alt="Firmware architecture: the boot order; the TIM6 interrupt reading the IMU at 2 kHz and the USART2 interrupt parsing CRSF; the main loop running one control cycle per gyro sample, from filtering and arming to the PID, mixer and motor outputs; the battery voltage on ADC1, sent back to the radio over CRSF; the blackbox records going to USB and to a log file on the SD card; and the USB storage mode that shows the card on the Mac as a drive." src="assets/architecture.svg">
</picture>

The diagram is drawn by [`tools/architecture_diagram.py`](tools/architecture_diagram.py). Run
`python3 tools/architecture_diagram.py` to rewrite both SVGs in `assets/`.

## Tuning from the logs

ArduPilot's gains for this quad were the starting point. Copied as they were, the roll axis oscillated at 50 Hz in
hover. The blackbox logs showed two causes:

- P and D were contributing equally to the oscillation;
- motor noise at 370–420 Hz was passing straight through the gyro filter into the D term.

Two changes fixed it. A throttle-tracking notch filter cut the motor noise reaching the motors from 16 to 6 µs.
Lowering roll P and D then removed the oscillation.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/roll-hover-dark.svg">
  <img alt="Roll rate during 0.4 s of steady hover. Top: LOG0008 with ArduPilot's gains, a regular 50 Hz oscillation of about ±80 °/s. Bottom: LOG0013 after the notch filter and the roll retune, nearly flat within a few °/s." src="assets/roll-hover.svg">
</picture>

A likely reason ArduPilot's gains don't carry over is the motor output: ArduPilot drove this ESC with DShot600, and
this firmware uses 250 Hz PWM, which adds about 2 ms of delay.

## Hardware

| Part              | Model                                            | Notes                                     |
|-------------------|--------------------------------------------------|-------------------------------------------|
| Frame             | Angel30                                          | 149 mm wheelbase                          |
| Flight controller | Matek H743-Mini                                  | STM32H743, 480 MHz, 2 MB flash, 8 MHz HSE |
| IMUs              | ICM42688-P (SPI1), ICM42605 (SPI4)               | on the FC                                 |
| Barometer         | DPS310 (I²C2)                                    | on the FC, not used yet                   |
| ESC               | Diatone Mamba F40_128K BL32 Mini, 4-in-1         | 40 A per motor, no BEC                    |
| Motors            | T-Motor Pacer P1604 KV2850 × 4                   |                                           |
| Props             | HQProp T3X2X3                                    | 3", 3 blades                              |
| Battery           | Fullymax 6S 1300 mAh 120C                        |                                           |
| Radio             | RadioMaster XR2 Nano receiver, Boxer transmitter | ExpressLRS 2.4 GHz, CRSF                  |

## Build, flash, test

The toolchain is STM32CubeMX (HAL and the CMake project) and STM32CubeCLT (`arm-none-eabi-gcc`, CMake, Ninja,
`STM32_Programmer_CLI`). The board is flashed over the STM32's built-in USB DFU bootloader, so no debug probe is
needed.

```sh
make build    # build/Debug/fc-firmware.elf
make flash    # hold BOOT while plugging in USB
make test     # host-side unit tests, no board needed
make logs     # copy the blackbox logs off the SD card
make help     # everything else
```

The control code (PID, mixer, notch, attitude, angle mode, CRSF parser) has no HAL dependency. That makes it
testable on the host: `make test` builds each module with the Mac's own compiler and runs it under AddressSanitizer
and UBSan. [`backup/README.md`](backup/README.md) explains how to put ArduPilot back on the board.

## Scope

Version 1 aims at a stable hover under manual control. GPS, an EKF, autonomous modes and OSD are out of scope.
Next on the list are expo and a throttle curve for smoother control. After that come altitude hold on the
barometer, then position hold with an optical-flow sensor.

## License

My own code is under the [MIT License](LICENSE). Third-party code keeps its own license:

- ST's HAL, CMSIS and USB library: the `LICENSE.txt` files in `Drivers/` and `Middlewares/`;
- FatFs: [`lib/fatfs/st_license.txt`](lib/fatfs/st_license.txt).

The ArduPilot firmware in `backup/` is an unmodified official build under GPLv3. Its source is the ArduPilot commit
named in [`backup/README.md`](backup/README.md).
