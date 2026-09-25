"""Draw the STM32H743 flash as sectors and regions: flash_map.py DUMP [OLDER_DUMP]

Each character is 2 KB: filled if it holds data, a dot if erased (0xFF).
With a second dump, chunks that differ between the two are marked X.
"""
import sys

BASE = 0x08000000
SECTOR = 128 * 1024
CHUNK = 2 * 1024
# ArduPilot's layout for this board, from hwdef.dat
REGIONS = [
    (0, 0, "BOOTLOADER", "\033[33m"),
    (1, 13, "APPLICATION", "\033[36m"),
    (14, 15, "PARAMETERS", "\033[35m"),
]
DIM, RED, BOLD, RESET = "\033[2m", "\033[1;31m", "\033[1m", "\033[0m"

flash = open(sys.argv[1], "rb").read()
older = open(sys.argv[2], "rb").read() if len(sys.argv) > 2 else None


def region_of(sector):
    return next(r for r in REGIONS if r[0] <= sector <= r[1])


print(f"\n{BOLD}  STM32H743 flash · 2 MB · 16 sectors × 128 KB · one character = 2 KB{RESET}\n")
for s in range(16):
    if s in (0, 8):
        print(f"  {BOLD}── Bank {1 if s == 0 else 2} " + "─" * 88 + RESET)
    first, last, name, colour = region_of(s)
    if s == first:
        print(f"  {colour}{BOLD}┌ {name} region{RESET}")

    data = flash[s * SECTOR:(s + 1) * SECTOR]
    bar = ""
    for c in range(0, SECTOR, CHUNK):
        chunk = data[c:c + CHUNK]
        if older and chunk != older[s * SECTOR + c:s * SECTOR + c + CHUNK]:
            bar += f"{RED}X{RESET}"
        elif set(chunk) <= {0xFF}:
            bar += f"{DIM}·{RESET}"
        else:
            bar += f"{colour}█{RESET}"
    used = len(data.rstrip(b"\xff"))
    size = f"{used / 1024:6.1f} KB" if used >= 1024 else f"{used:4} bytes"
    start = BASE + s * SECTOR
    print(f"  {colour}│{RESET} sector {s:>2}  0x{start:08X}–0x{start + SECTOR - 1:08X}  {bar}  "
          f"{size} up to last byte")
    if s == last:
        print(f"  {colour}└{RESET}")

print(f"\n  {DIM}·{RESET} erased (0xFF)   █ data" + (f"   {RED}X{RESET} changed since the older dump" if older else ""))
print("  A sector is hardware — the smallest block flash can erase. A region is software — sectors reserved for one job.\n")
