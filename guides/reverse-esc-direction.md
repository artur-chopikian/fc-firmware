# Reversing an ESC over DShot

Done once, on 2026-10-10, for M2 and M3. Written down because it comes back whenever an ESC is replaced,
and because getting here took three days.

The direction lives inside the ESC and survives a power cycle, so the flight firmware does not speak
DShot. `Core/Src/dshot.c` is a bench tool: it compiles with the project, but nothing calls it, so the
linker drops it from the image.

## What actually matters

- **Command 21** (`SPIN_DIRECTION_REVERSED`), **ten frames in a row**, **telemetry bit set**
- **Repeat the burst once a second from boot.** This is the part no protocol document mentions: a BLHeli
  that has armed refuses setting changes, and it arms after roughly a second of zero throttle. ArduPilot
  repeats at 1 Hz for exactly this reason — `AP_HAL_ChibiOS/RCOutput_serial.cpp`, `update_channel_masks()`
- **Then ten `SAVE_SETTINGS` (12) frames**, followed by ~50 ms of silence for the ESC to commit
- **Do not do both at every boot.** The save persists, so sending command 21 again next time reverses it
  back. That produced five power cycles alternating reversed, normal, reversed, normal, reversed
- Never leave a gap in the stream otherwise: 50 ms without frames reads as lost signal, the ESC disarms
  and then wants zero throttle again before accepting any

## Steps

1. **CubeMX.** Put the motor's timer on DShot timing: `Prescaler` 0, `Counter Period` 799, `Pulse` 0.
   TIM5 drives M3 and M4, TIM8 drives M1 and M2. Add a DMA request for `TIMx_UP`: memory to peripheral,
   word to word, normal mode, memory increment on, FIFO off. Generate code.
2. **`dshot.c`.** `DSHOT_ON_TIM8` picks TIM8 CH3N (M2) instead of TIM5 CH1 (M3). For M1 or M4, change the
   channel, the `CCER` bit and the `CCR` in that block — and remember a complementary pin needs `CCxNE`,
   not `CCxE`, plus `MOE` in `BDTR`.
3. **`main.c`.** In `USER CODE BEGIN 3`, send one frame per millisecond: `MOTOR_STOP` by default, and a
   burst of ten command-21 frames with the telemetry bit every second for the first six seconds, then ten
   `SAVE_SETTINGS`, then 50 ms of nothing. `git show 22303bc^:Core/Src/main.c` has the version that
   was used.
4. **Verify.** Flash a build that sends no command at all and power-cycle three times. The direction
   observed is then the ESC's own memory. With the command still being sent, a reversed motor proves
   nothing.
5. **Put everything back**: timers to `Prescaler` 239 / `Period` 3999, `Pulse` 1000, and the flight loop
   in `main.c`.

## Looking at the signal

Test leads are soldered to the **S5** pad (`PA2`, `TIM5_CH3`) and a GND pad — M3 only leaves the board
through a 1 mm connector that no probe can grip. `DSHOT_PROBE` mirrors the frame there, which needs PA2
configured as `TIM5_CH3` in CubeMX.

```
sigrok-cli -d fx2lafw --config samplerate=6m --channels D0 \
           --triggers D0=f --wait-trigger --samples 24000000 -o boot.sr
python3 tools/dshot_decode.py boot.sr
python3 tools/dshot_decode.py boot.sr --only 21
```

The trigger fires on the falling edge when the board is powered, so the capture starts at boot. 6 MHz
gives 20 samples per bit; cheap FX2LP clones drop samples above about 16 MHz on long captures.
