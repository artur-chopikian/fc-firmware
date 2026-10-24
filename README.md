# fc-firmware

Flight controller firmware written from scratch for one 3" quad. The goal for v1 is a stable hover under
manual control.

## Hardware

| Part              | Model                                            | Notes                                     |
|-------------------|--------------------------------------------------|-------------------------------------------|
| Frame             | Angel30                                          | 149 mm wheelbase                          |
| Flight controller | Matek H743-Mini                                  | STM32H743, 480 MHz, 2 MB flash, 8 MHz HSE |
| IMUs              | ICM42688-P (SPI1), ICM42605 (SPI4)               | on the FC                                 |
| Barometer         | DPS310 (I²C2)                                    | on the FC                                 |
| ESC               | Diatone Mamba F40_128K BL32 Mini, 4-in-1         | 40 A per motor, no BEC                    |
| Motors            | T-Motor Pacer P1604 KV2850 × 4                   |                                           |
| Props             | HQProp T3X2X3                                    | 3", 3 blades                              |
| Battery           | Fullymax 6S 1300 mAh 120C                        |                                           |
| Radio             | RadioMaster XR2 Nano receiver, Boxer transmitter | ExpressLRS 2.4 GHz, CRSF                  |

## Architecture

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/architecture-dark.svg">
  <img alt="Firmware architecture: the boot order; the TIM6 interrupt reading the IMU at 2 kHz and the USART2 interrupt parsing CRSF; the main loop running one control cycle per gyro sample, from filtering and arming to the PID, mixer and motor outputs; the battery voltage on ADC1, sent back to the radio over CRSF; the blackbox records going to USB and to a log file on the SD card; and the USB storage mode that shows the card on the Mac as a drive." src="assets/architecture.svg">
</picture>

The diagram is drawn by `tools/architecture_diagram.py`, with every box placed by hand in the script, so it changes
only when the script does. Run `python3 tools/architecture_diagram.py` to rewrite both SVGs in `assets/`.
