"""Decode DShot frames from a sigrok capture: dshot_decode.py FILE.sr [options]

Reads a .sr file written by sigrok-cli, measures every pulse on one channel and
decodes it as DShot: 16 bits MSB first, 11-bit value + telemetry bit + 4-bit CRC.
Each frame is printed bit by bit with the measured width next to the expected one,
so a frame that is subtly wrong shows up as a number, not as a hunch.

    sigrok-cli -d fx2lafw --config samplerate=24m --channels D0 --samples 2000000 -o frame.sr
    python3 tools/dshot_decode.py frame.sr

Options:
    --channel D0     which channel to decode (default: the first one in the file)
    --speed 300      DShot speed in kbit/s: 150, 300, 600 or 1200 (default: 300)
    --invert         the probe sees the signal inverted
    --frames 5       how many frames to print in full (default: 5)
    --raw RATE       FILE is raw bytes, one byte per sample, at RATE Hz
"""
import configparser
import io
import sys
import zipfile

SPEEDS = {150: 6.6667, 300: 3.3333, 600: 1.6667, 1200: 0.8333}  # us per bit period
ONE_FRACTION, ZERO_FRACTION = 0.75, 0.375
DIM, RED, GREEN, BOLD, RESET = "\033[2m", "\033[1;31m", "\033[32m", "\033[1m", "\033[0m"


def die(message):
    print(f"{RED}{message}{RESET}")
    sys.exit(1)


def read_sr(path, wanted):
    """Return (samples as a list of 0/1, sample rate in Hz, channel name)."""
    with zipfile.ZipFile(path) as z:
        meta = configparser.ConfigParser()
        meta.read_string(z.read("metadata").decode())
        section = next(s for s in meta.sections() if s.startswith("device "))
        rate = parse_rate(meta[section]["samplerate"])
        unitsize = int(meta[section].get("unitsize", 1))
        channels = {meta[section][k]: int(k[len("probe"):]) - 1
                    for k in meta[section] if k.startswith("probe")}
        if wanted is None:
            wanted = min(channels, key=lambda name: channels[name])
        if wanted not in channels:
            die(f"no channel {wanted} in the capture; it has {', '.join(sorted(channels))}")
        bit = channels[wanted]

        blob = b"".join(z.read(n) for n in sorted(
            (n for n in z.namelist() if n.startswith("logic-")),
            key=lambda n: int(n.rsplit("-", 1)[1])))

    byte, mask = bit // 8, 1 << (bit % 8)
    return [1 if blob[i + byte] & mask else 0
            for i in range(0, len(blob) - unitsize + 1, unitsize)], rate, wanted


def parse_rate(text):
    text = text.strip().replace(" ", "")
    for suffix, scale in (("GHz", 1e9), ("MHz", 1e6), ("kHz", 1e3), ("Hz", 1)):
        if text.endswith(suffix):
            return float(text[:-len(suffix)]) * scale
    return float(text)


def pulses(samples, rate, invert):
    """Every high pulse as (start index, rising edge to falling edge in us)."""
    if invert:
        samples = [1 - s for s in samples]
    out, start = [], None
    for i, level in enumerate(samples):
        if level and start is None:
            start = i
        elif not level and start is not None:
            out.append((start, (i - start) * 1e6 / rate))
            start = None
    return out


def group(found, period_us, rate):
    """Split the pulses into frames: a gap of more than two bit periods ends one."""
    limit = 2.5 * period_us * rate / 1e6
    frames, current = [], []
    for pulse in found:
        if current and pulse[0] - current[-1][0] > limit:
            frames.append(current)
            current = []
        current.append(pulse)
    if current:
        frames.append(current)
    return frames


def dshot_crc(value, telemetry):
    v = ((value & 0x7FF) << 1) | (telemetry & 1)
    return (v ^ (v >> 4) ^ (v >> 8)) & 0x0F


def report(frame, index, period_us, rate):
    one_us, zero_us = period_us * ONE_FRACTION, period_us * ZERO_FRACTION
    middle = (one_us + zero_us) / 2

    print(f"\n{BOLD}  Frame {index}{RESET}  {len(frame)} pulses"
          + ("" if len(frame) == 16 else f"  {RED}expected 16{RESET}"))
    print(f"  {DIM}bit  value  high time   expected    period   expected{RESET}")

    bits = []
    for n, (start, high_us) in enumerate(frame):
        bit = 1 if high_us > middle else 0
        bits.append(bit)
        want_us = one_us if bit else zero_us
        gap = (frame[n + 1][0] - start) * 1e6 / rate if n + 1 < len(frame) else None
        flag_high = "" if abs(high_us - want_us) < period_us * 0.1 else RED
        flag_gap = "" if gap is None or abs(gap - period_us) < period_us * 0.1 else RED
        line = (f"  {n:2d}      {bit}  {flag_high}{high_us:7.3f} us{RESET}  {DIM}{want_us:7.3f} us{RESET}")
        if gap is not None:
            line += f"  {flag_gap}{gap:7.3f} us{RESET}  {DIM}{period_us:7.3f} us{RESET}"
        print(line)

    if len(frame) != 16:
        return
    word = int("".join(str(b) for b in bits), 2)
    value, telemetry, crc = word >> 5, (word >> 4) & 1, word & 0x0F
    want = dshot_crc(value, telemetry)
    ok = crc == want
    print(f"  {BOLD}0x{word:04X}{RESET}  value {value}  telemetry {telemetry}  "
          f"crc {crc:X}  " + (f"{GREEN}crc ok{RESET}" if ok else f"{RED}crc should be {want:X}{RESET}"))
    print(f"  {DIM}{meaning(value)}{RESET}")


def meaning(value):
    names = {0: "MOTOR_STOP", 1: "BEEP1", 2: "BEEP2", 3: "BEEP3", 4: "BEEP4", 5: "BEEP5",
             7: "SPIN_DIRECTION_1", 8: "SPIN_DIRECTION_2", 9: "3D_MODE_OFF", 10: "3D_MODE_ON",
             12: "SAVE_SETTINGS", 20: "SPIN_DIRECTION_NORMAL", 21: "SPIN_DIRECTION_REVERSED"}
    if value in names:
        return f"command {value}: {names[value]}"
    if value < 48:
        return f"command {value}"
    return f"throttle {value} ({(value - 48) * 100 // 2000} % of range)"


def main(argv):
    if len(argv) < 2 or argv[1] in ("-h", "--help"):
        print(__doc__)
        return
    path, channel, speed, invert, limit, raw_rate = argv[1], None, 300, False, 5, None
    args = argv[2:]
    while args:
        flag = args.pop(0)
        if flag == "--channel":
            channel = args.pop(0)
        elif flag == "--speed":
            speed = int(args.pop(0))
        elif flag == "--invert":
            invert = True
        elif flag == "--frames":
            limit = int(args.pop(0))
        elif flag == "--raw":
            raw_rate = float(args.pop(0))
        else:
            die(f"unknown option {flag}")
    if speed not in SPEEDS:
        die(f"unknown DShot speed {speed}; try one of {', '.join(map(str, SPEEDS))}")
    period_us = SPEEDS[speed]

    if raw_rate:
        blob = open(path, "rb").read()
        samples, rate, channel = [b & 1 for b in blob], raw_rate, channel or "D0"
    else:
        samples, rate, channel = read_sr(path, channel)

    span_ms = len(samples) * 1e3 / rate
    print(f"\n{BOLD}  {path}{RESET}  channel {channel}  {rate / 1e6:.3f} MHz  "
          f"{len(samples)} samples  {span_ms:.2f} ms  DShot{speed}")
    if rate < 1e6 / period_us * 10:
        print(f"  {RED}sample rate is under ten points per bit period — widths will be coarse{RESET}")

    found = pulses(samples, rate, invert)
    if not found:
        die("  no pulses on this channel: wrong channel, wrong probe, or the line never goes high")
    frames = group(found, period_us, rate)

    good = sum(1 for f in frames if len(f) == 16)
    print(f"  {len(found)} pulses, {len(frames)} frames, {good} of them with 16 bits")
    if len(frames) > 1:
        starts = [f[0][0] for f in frames]
        gaps = [(b - a) * 1e3 / rate for a, b in zip(starts, starts[1:])]
        print(f"  frame interval {min(gaps):.3f}–{max(gaps):.3f} ms"
              f"  ({DIM}1000 / interval = the frame rate in Hz{RESET})")

    for i, frame in enumerate(frames[:limit]):
        report(frame, i, period_us, rate)
    if len(frames) > limit:
        print(f"\n  {DIM}{len(frames) - limit} more frames not shown; raise --frames to see them{RESET}")
    print()


if __name__ == "__main__":
    main(sys.argv)
