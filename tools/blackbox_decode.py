#!/usr/bin/env python3
"""Decode a blackbox capture from the flight controller's USB stream.

    cat /dev/cu.usbmodem* > bb.bin          # on the Mac, Ctrl-C to stop
    python3 tools/blackbox_decode.py bb.bin --csv out.csv

The stream carries two things at once: binary records at the loop rate (64 bytes in
version 2, 32 in version 1 - both are read),
and the one-per-second human-readable telemetry line. They are told apart by the
0xA5C3 magic that opens every record - ASCII text cannot contain 0xA5, so a text
line is simply skipped while hunting for the next record.

Capture always starts mid-record, so the first bytes are garbage by definition.
That is what the magic is for.

Two different discontinuities, and they must not be confused. A jump in `seq` means
records were genuinely lost - the ring overflowed or the host stopped reading. A jump
in `ticks` while `seq` stays continuous means the aircraft was disarmed: the firmware
only logs while armed, so the loop counter runs on while nothing is written. One
capture therefore holds as many arm sessions as you flew, and they are split here.

Plain struct, no dependencies.
"""
import argparse, collections, struct, sys

MAGIC = 0xA5C3

# Must match blackbox.c. Little-endian, packed. The version byte follows the magic,
# so it picks the layout before anything else is read.
#   magic ver flags seq spare ticks  gx gy gz  fx fy fz  m1 m2 m3 m4
#   v2 adds: sp[3] p[3] i[3] d[3] thr roll pitch spare2
RECS = {
    1: struct.Struct("<HBBHHI3h3h4H"),
    2: struct.Struct("<HBBHHI3h3h4H3h3h3h3hhhhH"),
}
assert RECS[1].size == 32 and RECS[2].size == 64
SIZE = min(r.size for r in RECS.values())

V2_COLS = [f"{t}_{ax}" for ax in "rpy" for t in ("sp", "p", "i", "d")] + ["thr", "roll", "pitch"]

FLAG_ARMED = 1 << 0
FLAG_LINK = 1 << 1
FLAG_ANGLE = 1 << 2   # v2 firmware with angle mode; 0 before it

LSB_PER_DPS = 16.4   # ICM42688-P at +-2000 dps
LOOP_US = 500        # 2 kHz


def decode(data):
    """Yield (record dict | text line). Resyncs on the magic after any gap."""
    i, n = 0, len(data)
    resyncs = 0
    text = bytearray()
    while i + SIZE <= n:
        rec = RECS.get(data[i + 2])
        if (data[i] == (MAGIC & 0xFF) and data[i + 1] == (MAGIC >> 8) and rec
                and i + rec.size <= n):
            text.clear() # a line is always written whole, so anything here is a fragment
            f = rec.unpack_from(data, i)
            r = {
                "ver": f[1], "flags": f[2], "seq": f[3], "ticks": f[5],
                "gx": f[6], "gy": f[7], "gz": f[8],
                "fx": f[9], "fy": f[10], "fz": f[11],
                "m1": f[12], "m2": f[13], "m3": f[14], "m4": f[15],
            }
            if f[1] >= 2:
                for k, ax in enumerate("rpy"):
                    r[f"sp_{ax}"] = f[16 + k] / 10.0
                    r[f"p_{ax}"] = f[19 + k] / 10000.0
                    r[f"i_{ax}"] = f[22 + k] / 10000.0
                    r[f"d_{ax}"] = f[25 + k] / 10000.0
                r["thr"] = f[28] / 10000.0
                r["roll"] = f[29] / 100.0
                r["pitch"] = f[30] / 100.0
            yield ("rec", r)
            i += rec.size
            continue
        b = data[i]
        if 32 <= b < 127:
            text.append(b)
        elif b in (10, 13):
            if text:
                yield ("text", bytes(text).decode("ascii", "replace"))
                text.clear()
        else:
            # A non-printable byte that is not a record start: whatever was being
            # collected is a fragment, not a line. Dropping it beats welding it to
            # the next one and reporting a telemetry line that was never sent.
            text.clear()
            resyncs += 1
        i += 1
    yield ("stats", {"resync_bytes": resyncs})


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("capture")
    ap.add_argument("--csv", help="write the records here")
    ap.add_argument("--show", type=int, default=5, help="print this many records")
    args = ap.parse_args()

    data = open(args.capture, "rb").read()
    recs, texts, skipped = [], [], 0
    for kind, v in decode(data):
        if kind == "rec":
            recs.append(v)
        elif kind == "text":
            texts.append(v)
        else:
            skipped = v["resync_bytes"]

    if not recs:
        raise SystemExit("no records found - is this the right capture, and is the "
                         "firmware the one with blackbox wired in?")

    print(f"{args.capture}: {len(data)} bytes")
    print(f"  records      {len(recs)}")
    print(f"  text lines   {len(texts)}")
    print(f"  bytes outside records  {skipped}  "
          f"({skipped / len(data) * 100:.2f}% - the lead-in plus any gap)")

    vers = sorted({r['ver'] for r in recs})
    print(f"  version      {vers}" + ("  !! mixed - two firmwares in one capture" if len(vers) > 1 else ""))

    # seq is 16 bits and wraps every 65536 records; step should always be 1.
    gaps, steps = [], collections.Counter()
    for a, b in zip(recs, recs[1:]):
        d = (b["seq"] - a["seq"]) & 0xFFFF
        steps[d] += 1
        if d != 1:
            gaps.append((a["seq"], b["seq"], d))
    lost = sum((d - 1) for _, _, d in gaps)
    print(f"  seq steps    {dict(steps.most_common(4))}")
    print(f"  records lost {lost}" + ("  <- the ring or the host dropped these" if lost else ""))
    for a, b, d in gaps[:5]:
        print(f"     gap {a} -> {b}  ({d - 1} missing)")

    armed = sum(1 for r in recs if r["flags"] & FLAG_ARMED)
    link = sum(1 for r in recs if r["flags"] & FLAG_LINK)
    angle = sum(1 for r in recs if r["flags"] & FLAG_ANGLE)
    print(f"  armed        {armed}/{len(recs)}      link {link}/{len(recs)}      angle mode {angle}/{len(recs)}")

    # The rate is only meaningful inside one arm session: between them the loop
    # counter runs on while nothing is logged, which would drag the average down.
    sessions = [[recs[0]]]
    for a, b in zip(recs, recs[1:]):
        (sessions[-1].append(b) if b["ticks"] - a["ticks"] == 1 else sessions.append([b]))
    print(f"\n  {len(sessions)} arm session(s):")
    prev = None
    for s in sessions:
        span = (s[-1]["ticks"] - s[0]["ticks"]) * LOOP_US / 1e6
        if prev is not None:
            print(f"      disarmed for {(s[0]['ticks'] - prev) * LOOP_US / 1e6:6.2f} s")
        thr = [r["m1"] for r in s]
        rate = len(s) / span if span > 0 else 0
        print(f"    {len(s):6d} records  {span:6.2f} s  {rate:5.0f} rec/s  "
              f"motors {min(thr)}..{max(thr)} us")
        prev = s[-1]["ticks"]

    for axis in ("gx", "gy", "gz"):
        v = [r[axis] / LSB_PER_DPS for r in recs]
        mean = sum(v) / len(v)
        print(f"  {axis}  min {min(v):8.1f}  max {max(v):8.1f}  mean {mean:7.2f}  deg/s")
    m = [max(r[f"m{k}"] for r in recs) for k in (1, 2, 3, 4)]
    print(f"  motors max   {m}  us")
    v2 = [r for r in recs if r["ver"] >= 2]
    if v2:
        for ax in "rpy":
            for term in ("sp", "p", "i", "d"):
                v = [r[f"{term}_{ax}"] for r in v2]
                print(f"  {term}_{ax:<2} min {min(v):9.4f}  max {max(v):9.4f}", end="")
            print()
        print(f"  thr  {min(r['thr'] for r in v2):.3f}..{max(r['thr'] for r in v2):.3f}   "
              f"roll {min(r['roll'] for r in v2):+.1f}..{max(r['roll'] for r in v2):+.1f}   "
              f"pitch {min(r['pitch'] for r in v2):+.1f}..{max(r['pitch'] for r in v2):+.1f} deg")

    if texts:
        print("\n  telemetry lines picked out of the same stream:")
        for line in texts[:3]:
            print(f"    {line}")

    if args.show:
        print(f"\n  first {args.show} records:")
        print("    seq    ticks       gx      gy      gz       fx      fy      fz   "
              "   m1   m2   m3   m4  flags")
        for r in recs[:args.show]:
            print(f"    {r['seq']:5d} {r['ticks']:8d}  {r['gx']:7d} {r['gy']:7d} {r['gz']:7d}  "
                  f"{r['fx']:7d} {r['fy']:7d} {r['fz']:7d}   "
                  f"{r['m1']:4d} {r['m2']:4d} {r['m3']:4d} {r['m4']:4d}   0x{r['flags']:02x}")

    if args.csv:
        with open(args.csv, "w") as f:
            # v2 columns only when every record has them: a mixed capture stays rectangular
            extra = V2_COLS if all(r["ver"] >= 2 for r in recs) else []
            f.write("t_s,seq,ticks,armed,link,angle,gx_dps,gy_dps,gz_dps,"
                    "fx_dps,fy_dps,fz_dps,m1,m2,m3,m4"
                    + "".join("," + c for c in extra) + "\n")
            t0 = recs[0]["ticks"]
            for r in recs:
                f.write(f"{(r['ticks'] - t0) * LOOP_US / 1e6:.6f},{r['seq']},{r['ticks']},"
                        f"{1 if r['flags'] & FLAG_ARMED else 0},"
                        f"{1 if r['flags'] & FLAG_LINK else 0},"
                        f"{1 if r['flags'] & FLAG_ANGLE else 0},"
                        f"{r['gx'] / LSB_PER_DPS:.3f},{r['gy'] / LSB_PER_DPS:.3f},"
                        f"{r['gz'] / LSB_PER_DPS:.3f},"
                        f"{r['fx'] / LSB_PER_DPS:.3f},{r['fy'] / LSB_PER_DPS:.3f},"
                        f"{r['fz'] / LSB_PER_DPS:.3f},"
                        f"{r['m1']},{r['m2']},{r['m3']},{r['m4']}"
                        + "".join(f",{r[c]:g}" for c in extra) + "\n")
        print(f"\n  wrote {args.csv}")


if __name__ == "__main__":
    main()
