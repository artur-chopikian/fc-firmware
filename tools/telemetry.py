#!/usr/bin/env python3
"""Print only the 1 Hz telemetry lines from the board's USB port.

While armed, the same port also carries the binary blackbox stream, which a terminal
shows as garbage. This keeps the text lines and drops the rest.

    python3 tools/telemetry.py                 # first /dev/cu.usbmodem*

Quit with Ctrl-C.
"""
import argparse, glob, os


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("port", nargs="?", help="default: first /dev/cu.usbmodem*")
    args = ap.parse_args()
    port = args.port or next(iter(sorted(glob.glob("/dev/cu.usbmodem*"))), None)
    if not port:
        raise SystemExit("no /dev/cu.usbmodem* port - is the board plugged in and running?")

    fd = os.open(port, os.O_RDONLY | os.O_NOCTTY)
    buf = b""
    try:
        while True:
            buf += os.read(fd, 4096)
            # A telemetry line starts with "arm=" and ends with CRLF; blackbox bytes around it are dropped.
            while True:
                start = buf.find(b"arm=")
                end = buf.find(b"\r\n", start) if start >= 0 else -1
                if start < 0 or end < 0:
                    buf = buf[-512:] if start < 0 else buf[start:]
                    break
                line = buf[start:end].decode("ascii", "replace")
                buf = buf[end + 2:]
                print(line, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
