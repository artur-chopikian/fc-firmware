#!/usr/bin/env python3
"""Replay an ArduPilot dataflash log through our attitude estimator and compare
its roll and pitch with ArduPilot's own (ATT, 10 Hz).

The estimator is the firmware's own Core/Src/attitude.c, built for the host as
build/host/replay_attitude; this script only feeds it and scores it. Use make:

    make replay                              # log_12, flight only
    make replay ARGS="--to 143"              # with the hand-flip after disarm

Needs numpy. The plot is ASCII, like gyro_spectrum.py.
"""
import argparse, os, subprocess, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gyro_spectrum import parse


def load(path, instance):
    msgs, labels = parse(path, {"GYR", "ACC", "ATT"})
    for name in ("GYR", "ACC", "ATT"):
        if name not in msgs:
            raise SystemExit(f"no {name} messages in {path}")
    G = np.array(msgs["GYR"], float)
    A = np.array(msgs["ACC"], float)
    T = np.array(msgs["ATT"], float)
    gl, al, tl = labels["GYR"], labels["ACC"], labels["ATT"]
    G = G[G[:, gl.index("I")] == instance]
    A = A[A[:, al.index("I")] == instance]
    if not len(G) or not len(A):
        raise SystemExit(f"IMU instance {instance} has no GYR or ACC")
    g_t = G[:, gl.index("SampleUS")]
    a_t = A[:, al.index("SampleUS")]
    gyro = G[:, [gl.index("GyrX"), gl.index("GyrY"), gl.index("GyrZ")]]
    acc = A[:, [al.index("AccX"), al.index("AccY"), al.index("AccZ")]]
    att = (T[:, tl.index("TimeUS")], T[:, tl.index("Roll")], T[:, tl.index("Pitch")])
    return g_t, gyro, a_t, acc, att


def wrap180(x):
    return (x + 180.0) % 360.0 - 180.0


def ascii_plot(t, ref, est, title, rows=16, cols=74):
    """Two traces against time: '.' ArduPilot, '*' ours, '#' where they overlap."""
    lo = min(ref.min(), est.min())
    hi = max(ref.max(), est.max())
    if hi - lo < 1.0:
        lo, hi = lo - 0.5, hi + 0.5
    grid = [[" "] * cols for _ in range(rows)]
    t0, t1 = t[0], t[-1]
    for series, ch in ((ref, "."), (est, "*")):
        for ti, v in zip(t, series):
            c = min(cols - 1, int((ti - t0) / (t1 - t0) * (cols - 1)))
            r = rows - 1 - int((v - lo) / (hi - lo) * (rows - 1))
            grid[r][c] = "#" if grid[r][c] not in (" ", ch) else ch
    print(f"\n{title}   '.' ArduPilot  '*' ours  '#' both")
    for r, line in enumerate(grid):
        v = hi - r * (hi - lo) / (rows - 1)
        print(f"{v:8.1f} |{''.join(line)}")
    print(f"{'':8} +{'-' * cols}")
    print(f"{'':9}{t0:<10.1f}{'time, s':^{cols - 20}}{t1:>10.1f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log")
    ap.add_argument("--instance", type=int, default=0,
                    help="IMU instance; GYR 2/3 share 0/1's timestamps with less noise, "
                         "probably post-filter (unverified) and with no ACC of their own")
    ap.add_argument("--bin", default="build/host/replay_attitude", help="host build of attitude.c")
    ap.add_argument("--from", dest="t_from", type=float, help="score from this time, s")
    ap.add_argument("--to", dest="t_to", type=float, help="score up to this time, s")
    args = ap.parse_args()

    g_t, gyro, a_t, acc, (att_t, att_roll, att_pitch) = load(args.log, args.instance)

    # Gyro and accel are separate samples, not pairs: each gyro step uses the
    # newest accel sample taken at or before it.
    ai = np.searchsorted(a_t, g_t, side="right") - 1
    start = int(np.argmax(ai >= 0))
    k = np.arange(start + 1, len(g_t))
    rec = np.empty((len(k), 7), "<f4")
    rec[:, 0] = (g_t[k] - g_t[k - 1]) * 1e-6
    rec[:, 1:4] = gyro[k]
    rec[:, 4:7] = acc[ai[k]]
    run = subprocess.run([args.bin], input=rec.tobytes(), capture_output=True)
    if run.returncode:
        sys.stderr.write(run.stderr.decode(errors="replace"))
        raise SystemExit(f"{args.bin} exited with {run.returncode}")
    out = np.frombuffer(run.stdout, "<f4").reshape(-1, 2)
    if len(out) != len(k):
        raise SystemExit(f"{args.bin} returned {len(out)} records for {len(k)}")
    roll = np.full(len(g_t), np.nan)
    pitch = np.full(len(g_t), np.nan)
    roll[k] = np.degrees(out[:, 0])
    pitch[k] = np.degrees(out[:, 1])

    # Score at ATT timestamps, with ours taken at the newest gyro step before each.
    sel = (att_t >= g_t[start + 1]) & (att_t <= g_t[-1])
    if args.t_from is not None:
        sel &= att_t >= args.t_from * 1e6
    if args.t_to is not None:
        sel &= att_t <= args.t_to * 1e6
    if not sel.any():
        raise SystemExit("no ATT samples in that window")
    gi = np.searchsorted(g_t, att_t[sel], side="right") - 1
    t = att_t[sel] * 1e-6

    print(f"{args.log}: IMU {args.instance}, {len(g_t)} gyro steps, "
          f"{len(a_t)} accel samples, {sel.sum()} ATT points over {t[-1] - t[0]:.1f} s")
    for name, ref, ours in (("roll", att_roll[sel], roll[gi]), ("pitch", att_pitch[sel], pitch[gi])):
        if np.isnan(ours).any():
            raise SystemExit(f"estimator returned NaN for {name}")
        err = wrap180(ours - ref)
        # Mean is reported apart from the spread: a constant offset (e.g. AHRS_TRIM)
        # is a different problem from an estimate that wanders.
        print(f"  {name:5}  mean {err.mean():+7.2f}°  std {err.std():6.2f}°  "
              f"max |err| {np.abs(err).max():6.2f}° at {t[np.argmax(np.abs(err))]:.1f} s")
        ascii_plot(t, ref, ours, name)


if __name__ == "__main__":
    main()
