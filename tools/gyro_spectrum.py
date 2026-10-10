#!/usr/bin/env python3
"""Noise spectrum of the gyro in an ArduPilot dataflash log, and what a first-order
low-pass would do to it.

The gyro sees real rotation (slow, tens of Hz) and motor vibration (fast, hundreds
of Hz) in the same signal. The D term differentiates, which amplifies the fast part
and sends it to the motors as heat. Filtering costs phase lag, which caps how high
P and D can go. The cutoff has to sit between the two, and only the data says where
that is.

    python3 tools/gyro_spectrum.py backup/logs/log_12_UnknownDate.bin

Needs numpy. No scipy, no matplotlib - the plot is ASCII on purpose, so it pastes
into a commit message.
"""
import argparse, collections, struct, sys
import numpy as np

HEAD = b"\xa3\x95"
FMT_TYPE = 0x80


def parse(path, wanted):
    """Walk the dataflash records and pull out the messages named in `wanted`.

    Returns {name: [(field, ...), ...]}. Format strings are decoded only for the
    few types we ask for; everything else is skipped by its declared length.
    """
    data = open(path, "rb").read()
    n = len(data)
    fmts = {}            # msg type -> (name, record length)
    specs = {}           # msg type -> (name, struct.Struct, labels)
    out = collections.defaultdict(list)
    i = 0
    while i + 3 <= n:
        if data[i:i + 2] != HEAD:
            i += 1
            continue
        t = data[i + 2]
        if t == FMT_TYPE:
            if i + 89 > n:
                break
            typ, ln, name, fmt, lab = struct.unpack_from("<BB4s16s64s", data, i + 3)
            name = name.rstrip(b"\x00").decode("ascii", "replace")
            fmts[typ] = (name, ln)
            if name in wanted:
                fmt = fmt.rstrip(b"\x00").decode("ascii", "replace")
                specs[typ] = (name, struct.Struct("<" + dataflash_fmt(fmt)),
                              lab.rstrip(b"\x00").decode("ascii", "replace").split(","))
            i += 89
            continue
        if t not in fmts:
            i += 1
            continue
        name, ln = fmts[t]
        if i + ln > n:
            break
        if t in specs:
            _, st, _ = specs[t]
            if st.size <= ln - 3:
                out[name].append(st.unpack_from(data, i + 3))
        i += ln
    labels = {name: lab for _, (name, _, lab) in specs.items()}
    return out, labels


# Only the type letters the messages we read actually use.
_FMT = {"B": "B", "b": "b", "H": "H", "h": "h", "I": "I", "i": "i",
        "f": "f", "d": "d", "Q": "Q", "q": "q", "N": "16s", "Z": "64s",
        "c": "h", "C": "H", "e": "i", "E": "I", "L": "i", "M": "B", "n": "4s"}


def dataflash_fmt(fmt):
    try:
        return "".join(_FMT[c] for c in fmt)
    except KeyError as e:
        raise SystemExit(f"unsupported dataflash format letter {e}")


def welch(x, fs, nperseg=4096):
    """Averaged periodogram. Hann window, 50% overlap, amplitude-corrected."""
    x = np.asarray(x, dtype=np.float64)
    x = x - x.mean()
    step = nperseg // 2
    segs = [x[s:s + nperseg] for s in range(0, len(x) - nperseg + 1, step)]
    if not segs:
        raise SystemExit("window too short for the segment size")
    w = np.hanning(nperseg)
    scale = 1.0 / (fs * (w ** 2).sum())
    acc = np.zeros(nperseg // 2 + 1)
    for s in segs:
        acc += np.abs(np.fft.rfft(s * w)) ** 2
    psd = acc / len(segs) * scale
    psd[1:-1] *= 2.0
    return np.fft.rfftfreq(nperseg, 1 / fs), psd, len(segs)


def iir_response(alpha, f, fs):
    """y += alpha*(x-y): magnitude, and phase lag in milliseconds."""
    z = np.exp(-2j * np.pi * f / fs)
    h = alpha / (1 - (1 - alpha) * z)
    with np.errstate(divide="ignore", invalid="ignore"):
        lag_ms = np.where(f > 0, -np.angle(h) / (2 * np.pi * np.maximum(f, 1e-9)) * 1e3, 0.0)
    return np.abs(h), lag_ms


def alpha_for_cutoff(fc, fs):
    return 1.0 - np.exp(-2 * np.pi * fc / fs)


def cutoff_for_alpha(alpha, fs):
    return -fs / (2 * np.pi) * np.log(1 - alpha)


def ascii_spectrum(f, psd, fmax, rows=22, cols=74):
    """Log-magnitude bars, linear in frequency up to fmax."""
    m = f <= fmax
    f, psd = f[m], psd[m]
    edges = np.linspace(0, fmax, cols + 1)
    idx = np.clip(np.digitize(f, edges) - 1, 0, cols - 1)
    binned = np.zeros(cols)
    for b in range(cols):
        sel = psd[idx == b]
        if sel.size:
            binned[b] = sel.max()
    db = 10 * np.log10(np.maximum(binned, 1e-20))
    top = db.max()
    floor = top - 60
    h = np.clip((db - floor) / (top - floor) * rows, 0, rows)
    lines = []
    for r in range(rows, 0, -1):
        line = "".join("#" if h[c] >= r else (":" if h[c] >= r - 0.5 else " ") for c in range(cols))
        label = f"{floor + (top - floor) * r / rows:6.0f}"
        lines.append(f"{label} dB |{line}")
    lines.append("       " + "+" + "-" * cols)
    ticks = [""] * (cols + 8)
    for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
        s = f"{fmax * frac:.0f}"
        pos = int(8 + frac * (cols - 1)) - (len(s) if frac == 1.0 else len(s) // 2)
        for k, ch in enumerate(s):
            if 0 <= pos + k < len(ticks):
                ticks[pos + k] = ch
    lines.append("".join(c or " " for c in ticks) + "  Hz")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--instance", type=int, help="IMU instance; default is the fastest one")
    ap.add_argument("--start", type=float, help="seconds into the log (default: skip the first third)")
    ap.add_argument("--dur", type=float, default=20.0, help="seconds to analyse (default 20)")
    ap.add_argument("--fmax", type=float, default=500.0, help="top of the plotted range")
    ap.add_argument("--alpha", type=float, default=0.24, help="the alpha currently in the firmware")
    args = ap.parse_args()

    print(f"reading {args.log} ...", file=sys.stderr)
    msgs, labels = parse(args.log, {"GYR"})
    if "GYR" not in msgs:
        raise SystemExit("no GYR messages - this log has no raw gyro")
    rec = np.array(msgs["GYR"], dtype=np.float64)   # TimeUS, I, SampleUS, X, Y, Z
    t_all, inst, x_all, y_all, z_all = rec[:, 0], rec[:, 1].astype(int), rec[:, 3], rec[:, 4], rec[:, 5]

    print("\nIMU instances in this log")
    chosen, best = None, -1.0
    for k in sorted(set(inst.tolist())):
        sel = inst == k
        tt = t_all[sel]
        span = (tt.max() - tt.min()) / 1e6
        rate = sel.sum() / span if span > 0 else 0
        print(f"  instance {k}:  {sel.sum():7d} samples   {span:6.1f} s   {rate:6.0f} Hz")
        if rate > best:
            chosen, best = k, rate
    if args.instance is not None:
        chosen = args.instance
    sel = inst == chosen
    t = t_all[sel] / 1e6
    t -= t[0]
    axes = {"roll (x)": x_all[sel], "pitch (y)": y_all[sel], "yaw (z)": z_all[sel]}

    dt = np.diff(t)
    fs = 1.0 / np.median(dt)
    start = args.start if args.start is not None else t[-1] / 3
    win = (t >= start) & (t < start + args.dur)
    if win.sum() < 8192:
        raise SystemExit(f"only {win.sum()} samples in the window; widen --dur or move --start")

    print(f"\nusing instance {chosen}: fs = {fs:.0f} Hz, window {start:.1f}..{start + args.dur:.1f} s, "
          f"{win.sum()} samples")
    print("gyro is logged in rad/s; shown here in deg/s\n")

    peaks = {}
    for name, v in axes.items():
        seg = np.degrees(v[win])
        f, psd, nseg = welch(seg, fs)
        amp = np.sqrt(np.maximum(psd, 0))            # deg/s per sqrt(Hz)
        print("=" * 86)
        print(f"{name}    rms {seg.std():6.2f} deg/s    {nseg} segments averaged")
        print("=" * 86)
        print(ascii_spectrum(f, psd, args.fmax))
        band = [(0, 20), (20, 50), (50, 100), (100, 200), (200, 350), (350, int(fs / 2))]
        print("\n  band            share of total power")
        total = np.trapezoid(psd, f)
        for lo, hi in band:
            m = (f >= lo) & (f < hi)
            share = np.trapezoid(psd[m], f[m]) / total * 100 if m.any() else 0.0
            bar = "#" * int(round(share / 2))
            print(f"  {lo:4d}-{hi:4d} Hz   {share:5.1f}%  {bar}")
        above = f > 30
        pk = f[above][np.argmax(psd[above])]
        peaks[name] = pk
        print(f"\n  strongest peak above 30 Hz: {pk:.0f} Hz")

    noise_pk = float(np.median(list(peaks.values())))
    print("\n" + "=" * 86)
    print("What a first-order low-pass would do   y += alpha * (x - y)")
    print("=" * 86)
    print(f"noise peak taken as {noise_pk:.0f} Hz (median across axes)\n")
    print(f"{'alpha':>7} {'cutoff':>8} {'gain @20Hz':>11} {'lag @20Hz':>10} "
          f"{'gain @peak':>11} {'attenuation':>12}")
    cands = sorted({round(args.alpha, 4)} |
                   {round(alpha_for_cutoff(fc, fs), 4) for fc in (40, 60, 80, 100, 120, 150, 200)})
    fq = np.array([20.0, noise_pk])
    for a in cands:
        mag, lag = iir_response(a, fq, fs)
        mark = "  <- in the firmware now" if abs(a - args.alpha) < 1e-9 else ""
        print(f"{a:7.4f} {cutoff_for_alpha(a, fs):7.0f} Hz {mag[0]:10.2f} "
              f"{lag[0]:9.2f} ms {mag[1]:10.3f} {20 * np.log10(mag[1]):9.1f} dB{mark}")
    print("\nPick the highest cutoff that still kills the peak: lag is what caps P and D.")


if __name__ == "__main__":
    main()
