"""Decode DShot frames from a sigrok capture: dshot_decode.py FILE.sr [options]

Reads a .sr file written by sigrok-cli, measures every pulse on one channel and
decodes it as DShot: 16 bits MSB first, 11-bit value + telemetry bit + 4-bit CRC.
Prints a summary of every distinct value seen, then a few frames bit by bit with
the measured width next to the expected one, so a frame that is subtly wrong shows
up as a number rather than as a hunch.

    sigrok-cli -d fx2lafw --config samplerate=24m --channels D0 --samples 500000 -o frame.sr
    python3 tools/dshot_decode.py frame.sr

Options:
    --channel D0     which channel to decode (default: the first one in the file)
    --speed 300      DShot speed in kbit/s: 150, 300, 600 or 1200 (default: 300)
    --invert         the probe sees the signal inverted
    --frames 5       how many frames to print in full (default: 5)
    --only 21        print only frames carrying this value, and all of them
    --raw RATE       FILE is raw bytes, one byte per sample, at RATE Hz
"""
import configparser
import re
import sys
import zipfile
from collections import Counter

SPEEDS = {150: 6.6667, 300: 3.3333, 600: 1.6667, 1200: 0.8333}  # us per bit period
ONE_FRACTION, ZERO_FRACTION = 0.75, 0.375
DIM, RED, GREEN, BOLD, RESET = "\033[2m", "\033[1;31m", "\033[32m", "\033[1m", "\033[0m"

COMMANDS = {0: "MOTOR_STOP", 1: "BEEP1", 2: "BEEP2", 3: "BEEP3", 4: "BEEP4", 5: "BEEP5",
            6: "ESC_INFO", 7: "SPIN_DIRECTION_1", 8: "SPIN_DIRECTION_2", 9: "3D_MODE_OFF",
            10: "3D_MODE_ON", 11: "SETTINGS_REQUEST", 12: "SAVE_SETTINGS",
            20: "SPIN_DIRECTION_NORMAL", 21: "SPIN_DIRECTION_REVERSED"}


def die(message):
    print(f"{RED}{message}{RESET}")
    sys.exit(1)


def read_sr(path, wanted):
    """Return (one byte per sample holding 0 or 1, sample rate in Hz, channel name)."""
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
    if unitsize > 1:
        blob = blob[byte::unitsize]
    # translate() does the whole capture in C: one byte in, 0 or 1 out
    return blob.translate(bytes(1 if i & mask else 0 for i in range(256))), rate, wanted


def parse_rate(text):
    text = text.strip().replace(" ", "")
    for suffix, scale in (("GHz", 1e9), ("MHz", 1e6), ("kHz", 1e3), ("Hz", 1)):
        if text.endswith(suffix):
            return float(text[:-len(suffix)]) * scale
    return float(text)


def pulses(levels, invert, longest):
    """Every high pulse as (first sample, length in samples), found by regex over the capture.

    Anything longer than one bit period is not a DShot bit: an unpowered pin floats high,
    and that shows up as a single pulse seconds long. Counted separately, not decoded."""
    if invert:
        levels = levels.translate(bytes(1 - (i & 1) for i in range(256)))
    out, idle = [], 0
    for m in re.finditer(b"\x01+", levels):
        if m.end() - m.start() > longest:
            idle += 1
        else:
            out.append((m.start(), m.end() - m.start()))
    return out, idle


def group(found, period_samples):
    """Split the pulses into frames: a gap of more than two bit periods ends one."""
    limit = 2.5 * period_samples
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


def decode(frame, middle_samples):
    """(word, value, telemetry, crc, crc_ok) for a 16-pulse frame, or None."""
    if len(frame) != 16:
        return None
    word = 0
    for _, high in frame:
        word = (word << 1) | (1 if high > middle_samples else 0)
    value, telemetry, crc = word >> 5, (word >> 4) & 1, word & 0x0F
    return word, value, telemetry, crc, crc == dshot_crc(value, telemetry)


def meaning(value):
    if value in COMMANDS:
        return f"command {value}: {COMMANDS[value]}"
    if value < 48:
        return f"command {value}"
    return f"throttle {value} ({(value - 48) * 100 // 2000} % of range)"


def report(frame, index, period_us, rate):
    one_us, zero_us = period_us * ONE_FRACTION, period_us * ZERO_FRACTION
    middle = (one_us + zero_us) / 2
    us = 1e6 / rate

    print(f"\n{BOLD}  Frame {index}{RESET}  {len(frame)} pulses"
          + ("" if len(frame) == 16 else f"  {RED}expected 16{RESET}"))
    print(f"  {DIM}bit  value  high time   expected    period   expected{RESET}")

    for n, (start, high) in enumerate(frame):
        high_us = high * us
        bit = 1 if high_us > middle else 0
        want_us = one_us if bit else zero_us
        gap = (frame[n + 1][0] - start) * us if n + 1 < len(frame) else None
        flag_high = "" if abs(high_us - want_us) < period_us * 0.1 else RED
        flag_gap = "" if gap is None or abs(gap - period_us) < period_us * 0.1 else RED
        line = f"  {n:2d}      {bit}  {flag_high}{high_us:7.3f} us{RESET}  {DIM}{want_us:7.3f} us{RESET}"
        if gap is not None:
            line += f"  {flag_gap}{gap:7.3f} us{RESET}  {DIM}{period_us:7.3f} us{RESET}"
        print(line)

    got = decode(frame, middle / us)
    if got:
        word, value, telemetry, crc, ok = got
        print(f"  {BOLD}0x{word:04X}{RESET}  value {value}  telemetry {telemetry}  crc {crc:X}  "
              + (f"{GREEN}crc ok{RESET}" if ok
                 else f"{RED}crc should be {dshot_crc(value, telemetry):X}{RESET}"))
        print(f"  {DIM}{meaning(value)}{RESET}")


def main(argv):
    if len(argv) < 2 or argv[1] in ("-h", "--help"):
        print(__doc__)
        return
    path, channel, speed, invert, limit, raw_rate, only = argv[1], None, 300, False, 5, None, None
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
        elif flag == "--only":
            only = int(args.pop(0))
        elif flag == "--raw":
            raw_rate = float(args.pop(0))
        else:
            die(f"unknown option {flag}")
    if speed not in SPEEDS:
        die(f"unknown DShot speed {speed}; try one of {', '.join(map(str, SPEEDS))}")
    period_us = SPEEDS[speed]

    if raw_rate:
        blob = open(path, "rb").read()
        levels = blob.translate(bytes(i & 1 for i in range(256)))
        rate, channel = raw_rate, channel or "D0"
    else:
        levels, rate, channel = read_sr(path, channel)

    print(f"\n{BOLD}  {path}{RESET}  channel {channel}  {rate / 1e6:.3f} MHz  "
          f"{len(levels)} samples  {len(levels) * 1e3 / rate:.2f} ms  DShot{speed}")
    if rate * period_us / 1e6 < 10:
        print(f"  {RED}under ten samples per bit period — widths will be coarse{RESET}")

    period_samples = period_us * rate / 1e6
    found, idle = pulses(levels, invert, period_samples)
    if idle:
        print(f"  {DIM}{idle} stretch(es) of the line held high longer than a bit period, ignored"
              f" — normally the pin floating before the board is powered{RESET}")
    if not found:
        die("  no pulses on this channel: wrong channel, wrong probe, or the line never goes high")

    middle_samples = period_samples * (ONE_FRACTION + ZERO_FRACTION) / 2
    frames = group(found, period_samples)

    # Summary first: with thousands of frames this is the answer, and the detail is just evidence
    tally, bad, short = Counter(), 0, 0
    for frame in frames:
        got = decode(frame, middle_samples)
        if got is None:
            short += 1
        elif not got[4]:
            bad += 1
        else:
            tally[(got[1], got[2])] += 1

    print(f"  {len(found)} pulses, {len(frames)} frames")
    if len(frames) > 1:
        starts = [f[0][0] for f in frames]
        gaps = [(b - a) * 1e3 / rate for a, b in zip(starts, starts[1:])]
        print(f"  frame interval {min(gaps):.3f}–{max(gaps):.3f} ms")
    print(f"  {GREEN}{sum(tally.values())} decoded{RESET}"
          + (f", {RED}{bad} with a bad CRC{RESET}" if bad else "")
          + (f", {RED}{short} not 16 bits{RESET}" if short else ""))

    print(f"\n  {DIM}value  telem  count   meaning{RESET}")
    for (value, telemetry), count in sorted(tally.items()):
        print(f"  {value:5d}  {telemetry:5d}  {count:5d}   {meaning(value)}")

    shown = [(i, f) for i, f in enumerate(frames)]
    if only is not None:
        shown = [(i, f) for i, f in shown
                 if (got := decode(f, middle_samples)) and got[1] == only]
        print(f"\n  {BOLD}{len(shown)} frames carrying value {only}{RESET}")
        limit = len(shown)
    for i, frame in shown[:limit]:
        report(frame, i, period_us, rate)
    if len(shown) > limit:
        print(f"\n  {DIM}{len(shown) - limit} more frames not shown; raise --frames{RESET}")
    print()


if __name__ == "__main__":
    main(sys.argv)
