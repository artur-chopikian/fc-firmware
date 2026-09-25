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
