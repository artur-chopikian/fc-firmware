#!/usr/bin/env python3
"""Draw the firmware architecture diagram as standalone SVG, light and dark.

    python3 tools/architecture_diagram.py               # assets/architecture{,-dark}.svg
    python3 tools/architecture_diagram.py --html docs/diagrams/system-architecture.html

The SVGs are made to be shown as <img> in README.md: one embedded <style>, system fonts,
no scripts or external files - GitHub's image proxy would block them. Every box and arrow
is placed by hand below, so a change in the firmware means an edit here.

Plain Python, no dependencies.
"""
import argparse, math, os
from html import escape

W, H = 1280, 1276
DY = 24  # everything under the boot strip moves down by this, to leave room for the storage branch

SANS = "-apple-system, BlinkMacSystemFont, 'Segoe UI', Helvetica, Arial, sans-serif"
MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, 'Liberation Mono', monospace"
SERIF = "Georgia, 'Times New Roman', serif"

THEMES = {
    "light": dict(
        paper="#f5f5f5", node="#ffffff", ink="#2d3142", muted="#4f5d75", soft="#5f687c",
        rule_solid="#bfc0c0", link="#2e5aa8",
        store="rgba(45,49,66,0.05)",
        zone="rgba(45,49,66,0.02)", zone_line="rgba(45,49,66,0.16)",
        zone_text="rgba(45,49,66,0.60)",
        # group: stroke, header text, tint base; the base goes on at fill_a (boxes) and zone_a (zones)
        groups=dict(irq=("#8a6aa0", "#5e4374", "#7a5a8f"), loop=("#4d8a80", "#2f6159", "#3f7a73"),
                    log=("#a8803c", "#6e4f16", "#9a6f2a"), hw=("#6d788c", "#46505f", "#5a6478"),
                    mac=("#a86e5c", "#7a4434", "#9a5a48")),
        fill_a=0.12, zone_a=0.06),
    "dark": dict(
        paper="#2d3142", node="#393e53", ink="#f5f5f5", muted="#c8c9c9", soft="#a3acbd",
        rule_solid="rgba(191,192,192,0.30)", link="#7aa3e0",
        store="rgba(245,245,245,0.06)",
        zone="rgba(245,245,245,0.02)", zone_line="rgba(245,245,245,0.16)",
        zone_text="rgba(245,245,245,0.55)",
        groups=dict(irq=("#b598c9", "#d3bfe0", "#b598c9"), loop=("#7fbcb2", "#b0dcd4", "#7fbcb2"),
                    log=("#d0aa66", "#e6cd9c", "#d0aa66"), hw=("#9aa6bb", "#c4cdda", "#9aa6bb"),
                    mac=("#d29a86", "#e8c3b6", "#d29a86")),
        fill_a=0.14, zone_a=0.06),
}
# Every text/background pair in both themes is at least 4.5:1 (WCAG AA), small sublabels included

GROUP_NAMES = (("irq", "interrupts"), ("loop", "main loop"), ("log", "logging"), ("hw", "hardware"),
               ("mac", "Mac"))

# Type sizes are large for a 1280 canvas on purpose: GitHub shows it at ~900 px, a 0.7 scale
NAME, SUB, LAB = 14, 11, 10

# Loop rows: name, detail. Order is the order in main.c.
CYCLE = [
    ("Take sample", "copy imu_raw, clear flag"),
    ("Gyro notch + low-pass", "notch ~390 Hz ∝ √thr, α 0.24"),
    ("Gyro calibration", "1000 still samples → bias"),
    ("Attitude", "complementary, gyro + accel"),
    ("Arming / failsafe", "arm < 25° tilt; no link 0.5 s → off"),
    ("Sticks → setpoints", "ch 8: acro or angle mode"),
    ("Rate PID × 3", "D on gyro, I clamped"),
    ("Mixer", "quad X, rig ceiling 0.65"),
    ("Motor outputs", "1000–2000 µs, idle 0.07"),
    ("Blackbox record", "armed only: blackbox_frame"),
    ("SD log poll", "sdlog_poll(): never waits"),
    ("Battery", "~1 Hz LPF; 10 Hz to the radio"),
    ("Watchdog refresh", "HAL_IWDG_Refresh()"),
]
EVERY_PASS = [
    ("Telemetry line", "1 Hz: health, vbat filtered"),
    ("Storage request", "disarmed + log idle → reset"),
    ("USB flush", "≤512-B chunk to CDC"),
]
BOOT = [
    ("Clocks", ["HSE 8 → 480 MHz", "VOS0, latency 4"]),
    ("Peripherals", ["SPI1, UART, ADC1", "TIM5, TIM6, TIM8"]),
    ("Storage flag?", ["set → storage", "clear → go on"]),
    ("USB, ADC cal", ["CDC serial port", "battery_init()"]),
    ("PWM start", ["TIM5 CH1/2", "TIM8 CH2N/3N"]),
    ("SD log file", ["trim finished,", "new one, erase"]),
    ("Sensors, PID", ["IMU low-noise", "attitude, 3 PIDs"]),
    ("IRQs on", ["TIM6 update", "USART2 RX"]),
    ("Watchdog", ["IWDG1 starts", "50 ms, no stop"]),
]

ROW_X, ROW_W, ROW_H = 412, 392, 32
ROWS_Y = [220 + 40 * i for i in range(len(CYCLE))]
PASS_Y = [776 + 40 * i for i in range(len(EVERY_PASS))]
HW_Y, HW_H = 976, 64
MAC_Y, MAC_H = 1096, 64


def rc(i):  # centre y of cycle row i, 1-based
    return ROWS_Y[i - 1] + 16


def pc(i):
    return PASS_Y[i - 1] + 16


def e(t):
    return escape(t, quote=True)


def grid4(v):
    return int(math.ceil(v / 4.0) * 4)


def css(p, root):
    rules = f"""
.bg, .mask {{ fill: {p['paper']}; }}
.zone {{ fill: {p['zone']}; stroke: {p['zone_line']}; stroke-width: 0.8; }}
.z-mode {{ fill: {p['zone']}; stroke: {p['soft']}; stroke-width: 0.8; stroke-dasharray: 5 4; }}
.inner {{ fill: none; stroke: {p['rule_solid']}; stroke-width: 0.8; stroke-dasharray: 3 3; }}
.n {{ fill: {p['node']}; stroke: {p['ink']}; stroke-width: 1; }}
.n-store {{ fill: {p['store']}; stroke: {p['muted']}; stroke-width: 1; }}
.rule {{ stroke: {p['zone_line']}; stroke-width: 0.8; }}
.a-data {{ fill: none; stroke: {p['muted']}; stroke-width: 1.2; }}
.a-ctrl {{ fill: none; stroke: {p['muted']}; stroke-width: 1; stroke-dasharray: 5 4; }}
.a-irq {{ fill: none; stroke: {p['link']}; stroke-width: 1.2; }}
.mk-data, .mk-ctrl {{ fill: {p['muted']}; }}
.mk-irq {{ fill: {p['link']}; }}
.tag-box {{ fill: none; stroke: {p['soft']}; stroke-width: 0.8; }}
.tag-txt {{ fill: {p['soft']}; font: 500 8px {MONO}; letter-spacing: 0.06em; }}
.t-name {{ fill: {p['ink']}; font: 600 {NAME}px {SANS}; }}
.t-sub {{ fill: {p['muted']}; font: 400 {SUB}px {MONO}; }}
.t-num {{ fill: {p['soft']}; font: 500 {SUB}px {MONO}; }}
.t-lab {{ fill: {p['soft']}; font: 400 {LAB}px {MONO}; letter-spacing: 0.04em; }}
.t-lab-irq {{ fill: {p['link']}; font: 400 {LAB}px {MONO}; letter-spacing: 0.04em; }}
.t-eye {{ fill: {p['soft']}; font: 500 {LAB}px {MONO}; letter-spacing: 0.12em; }}
.t-col {{ fill: {p['muted']}; font: 600 {LAB}px {MONO}; letter-spacing: 0.14em; }}
.t-zone {{ fill: {p['zone_text']}; font: 600 {LAB}px {MONO}; letter-spacing: 0.14em; }}
.t-call {{ fill: {p['muted']}; font: italic 400 15px {SERIF}; }}
.t-leg {{ fill: {p['muted']}; font: 400 {SUB}px {MONO}; }}
"""
    for g, (stroke, text, base) in p["groups"].items():
        rgb = ",".join(str(int(base[i:i + 2], 16)) for i in (1, 3, 5))
        rules += (f".z-{g} {{ fill: rgba({rgb},{p['zone_a']}); stroke: {stroke}; stroke-width: 0.8; "
                  f"stroke-opacity: 0.55; }}\n"
                  f".b-{g} {{ fill: rgba({rgb},{p['fill_a']}); stroke: {stroke}; stroke-width: 1; }}\n"
                  f".h-{g} {{ fill: {text}; font: 600 {LAB}px {MONO}; letter-spacing: 0.14em; }}\n"
                  f".tag-{g}-box {{ fill: none; stroke: {stroke}; stroke-width: 0.8; }}\n"
                  f".tag-{g}-txt {{ fill: {text}; font: 600 8px {MONO}; letter-spacing: 0.06em; }}\n")
    rules += f".r {{ fill: {p['node']}; stroke: {p['groups']['loop'][0]}; stroke-width: 0.8; stroke-opacity: 0.6; }}\n"
    rules += f".t-loop {{ fill: {p['groups']['loop'][1]}; font: 600 {NAME}px {SANS}; }}\n"
    # Scoped to this SVG's id, so the light and dark copies can share one HTML page
    return "\n".join(f"#{root} {r}" if r.strip() else r for r in rules.strip().split("\n"))


def build(theme):
    p = THEMES[theme]
    root = "arch" if theme == "light" else "arch-dark"
    out = []
    add = out.append

    def lab_w(text):
        return grid4(len(text) * LAB * 0.66 + 10)

    def label(cx, cy, text, cls="t-lab", side="center"):
        w = lab_w(text)
        x = cx - w / 2 if side == "center" else (cx if side == "right" else cx - w)
        add(f'<rect class="mask" x="{x:g}" y="{cy - 7}" width="{w}" height="14" rx="2"/>')
        add(f'<text class="{cls}" x="{x + w / 2:g}" y="{cy + 3.5:g}" text-anchor="middle">{e(text)}</text>')

    def arrow(d, kind="data"):
        add(f'<path class="a-{kind}" d="{d}" marker-end="url(#{root}-m-{kind})"/>')

    def tag(x, y, text, cls="tag"):
        w = max(20, grid4(len(text) * 8 * 0.66 + 8))
        add(f'<rect class="{cls}-box" x="{x}" y="{y}" width="{w}" height="12" rx="2"/>')
        add(f'<text class="{cls}-txt" x="{x + w / 2:g}" y="{y + 9}" text-anchor="middle">{e(text)}</text>')

    def node(x, y, w, h, cls, name, subs=(), tagtext=None):
        tagcls = "tag-" + cls[2:] if cls.startswith("b-") else "tag"
        add(f'<rect class="mask" x="{x}" y="{y}" width="{w}" height="{h}" rx="6"/>')
        add(f'<rect class="{cls}" x="{x}" y="{y}" width="{w}" height="{h}" rx="6"/>')
        if tagtext:
            tag(x + 8, y + 6, tagtext, tagcls)
        cx = x + w / 2
        top = y + (h - (16 + 13 * len(subs))) / 2 + (7 if tagtext else 0)
        add(f'<text class="t-name" x="{cx:g}" y="{top + 12:g}" text-anchor="middle">{e(name)}</text>')
        for i, s in enumerate(subs):
            add(f'<text class="t-sub" x="{cx:g}" y="{top + 27 + 13 * i:g}" text-anchor="middle">{e(s)}</text>')

    def zone(x, y, w, h, text, lx=None, g=None):
        add(f'<rect class="{"z-" + g if g else "zone"}" x="{x}" y="{y}" width="{w}" height="{h}" rx="8"/>')
        lw = grid4(len(text) * LAB * 0.76 + 12)
        lx = x + 12 if lx is None else lx
        add(f'<rect class="mask" x="{lx}" y="{y - 7}" width="{lw}" height="14" rx="2"/>')
        cls = "h-" + g if g else "t-zone"
        add(f'<text class="{cls}" x="{lx + lw / 2:g}" y="{y + 3.5:g}" text-anchor="middle">{e(text)}</text>')

    add(f'<svg id="{root}" xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
        f'role="img" aria-labelledby="{root}-title {root}-desc">')
    add(f'<title id="{root}-title">fc-firmware architecture</title>')
    add(f'<desc id="{root}-desc">Architecture of the flight controller firmware: the boot order, the TIM6 and '
        'USART2 interrupts that capture IMU samples and CRSF channels, the main loop that runs the control cycle '
        'from gyro filtering to motor outputs, the battery voltage on ADC1 and back to the radio over CRSF, the blackbox records that go to USB and to the SD card, and the '
        'USB storage mode that shows the card to the Mac as a drive.</desc>')
    add(f'<style>{css(p, root)}</style>')
    add('<defs>')
    for k in ("data", "ctrl", "irq"):
        add(f'<marker id="{root}-m-{k}" markerWidth="8" markerHeight="6" refX="7" refY="3" orient="auto">'
            f'<polygon class="mk-{k}" points="0 0, 8 3, 0 6"/></marker>')
    add('</defs>')
    add(f'<rect class="bg" width="{W}" height="{H}"/>')

    # ---- zones and the loop container, painted before the arrows
    add(f'<g transform="translate(0,{DY})">')
    zone(24, 112, 1232, 824, "FIRMWARE · STM32H743 · 480 MHz")
    zone(24, 948, 1232, 108, "HARDWARE", lx=744, g="hw")
    zone(356, 1072, 900, 132, "HOST · MAC", g="mac")
    add('<rect class="z-irq" x="32" y="128" width="320" height="792" rx="8"/>')
    add('<rect class="z-mode" x="840" y="128" width="412" height="204" rx="8"/>')
    add('<rect class="z-log" x="840" y="356" width="412" height="564" rx="8"/>')
    add('<text class="h-irq" x="192" y="148" text-anchor="middle">INTERRUPTS · PRE-EMPT THE LOOP</text>')
    add('<text class="t-col" x="856" y="148">USB STORAGE MODE · ONE BOOT</text>')
    add('<text class="h-log" x="1046" y="376" text-anchor="middle">LOGGING</text>')
    add('<rect class="z-loop" x="364" y="152" width="464" height="752" rx="8"/>')
    add('<text class="t-loop" x="380" y="174">Main loop</text>')
    add('<text class="t-sub" x="380" y="190">while (1) · thread mode · nothing blocks</text>')
    add('<rect class="inner" x="404" y="198" width="408" height="542" rx="6"/>')
    add('<text class="t-eye" x="416" y="213">IF GYRO_READY · ONE CONTROL CYCLE · 500 µs</text>')
    add('<text class="t-eye" x="416" y="767">EVERY PASS</text>')

    add('</g>')

    # ---- boot strip
    add('<text class="t-col" x="36" y="22">BOOT ORDER · main() BEFORE while (1)</text>')
    # flag set: down from chip 3, along under the strip, into the storage panel
    arrow(f"M368,100 V104 Q368,112 376,112 H1172 Q1180,112 1180,120 V{128 + DY - 1}")
    label(560, 125, "FLAG SET")
    bx0, bw, bg, by, bh = 36, 120, 16, 32, 68
    for i in range(len(BOOT) - 1):
        x1 = bx0 + i * (bw + bg) + bw
        arrow(f"M{x1},{by + bh // 2} H{x1 + bg - 1}")
    for i, (name, subs) in enumerate(BOOT):
        x = bx0 + i * (bw + bg)
        add(f'<rect class="mask" x="{x}" y="{by}" width="{bw}" height="{bh}" rx="6"/>')
        add(f'<rect class="n" x="{x}" y="{by}" width="{bw}" height="{bh}" rx="6"/>')
        tag(x + 6, by + 6, str(i + 1))
        add(f'<text class="t-name" x="{x + bw / 2:g}" y="{by + 34}" text-anchor="middle">{e(name)}</text>')
        for j, s in enumerate(subs):
            add(f'<text class="t-sub" x="{x + bw / 2:g}" y="{by + 49 + 12 * j}" text-anchor="middle">{e(s)}</text>')

    add(f'<g transform="translate(0,{DY})">')

    # ---- arrows
    # IMU -> TIM6 ISR -> shared sample -> row 1
    arrow(f"M108,{HW_Y} V381")
    label(116, 640, "SPI1 BURST", side="right")
    arrow("M108,296 V261")
    arrow(f"M180,{rc(1)} H411")
    label(296, rc(1) - 15, "COPY + CLEAR")
    # receiver -> USART2 ISR -> CRSF state -> rows 5 and 6
    arrow(f"M268,{HW_Y} V577", "irq")
    label(260, 740, "IRQ PER BYTE", "t-lab-irq", side="left")
    arrow("M268,496 V457")
    arrow(f"M340,{rc(5)} H411")
    label(376, rc(5) - 15, "LINK AGE")
    arrow(f"M340,{rc(6)} H411")
    label(376, rc(6) - 15, "CHANNELS")
    # battery -> radio: row 12 back down to the receiver, hopping the PWM line
    arrow(f"M{ROW_X},{rc(12)} H392 A8,8 0 0,0 376,{rc(12)} H332 Q324,{rc(12)} 324,{rc(12) + 8} V{HW_Y - 1}")
    label(324, 860, "CRSF BATTERY")
    # loop -> ESCs, loop -> IWDG, down the container's left margin
    arrow(f"M{ROW_X},{rc(9)} H392 Q384,{rc(9)} 384,{rc(9) + 8} V{HW_Y - 1}")
    label(392, 960, "PWM PULSE", side="right")
    arrow(f"M{ROW_X},{rc(13)} H404 Q396,{rc(13)} 396,{rc(13) + 8} V916 Q396,924 404,924 H636 "
          f"Q644,924 644,932 V{HW_Y - 1}", "ctrl")
    label(520, 911, "REFRESH")
    # battery -> row 12, up the gap between the loop and logging, hopping two row arrows
    arrow(f"M834,{HW_Y} V{pc(3) + 8} A8,8 0 0,0 834,{pc(3) - 8} V{pc(1) + 8} A8,8 0 0,0 834,{pc(1) - 8} "
          f"V{rc(12) + 8} Q834,{rc(12)} 826,{rc(12)} H{ROW_X + ROW_W + 1}")
    # loop -> logging
    right = ROW_X + ROW_W
    arrow(f"M{right},{rc(10)} H859")
    arrow("M952,624 V771")
    label(960, 690, "64-B RECORD", side="right")
    arrow("M1044,588 H1084 Q1092,588 1092,580 V557")
    label(1100, 572, "SAME RECORD", side="right")
    arrow(f"M{right},{rc(11)} H944 A8,8 0 0,1 960,{rc(11)} H1059", "ctrl")  # hops the record line
    arrow("M1212,556 V607")
    arrow(f"M1120,680 V{HW_Y - 1}")
    label(1112, 716, "IDMA WRITE", side="left")
    arrow(f"M1184,{HW_Y} V681", "irq")
    label(1192, 800, "DONE", "t-lab-irq", side="right")
    arrow(f"M{right},{pc(1)} H859")
    arrow(f"M{right},{pc(3)} H859", "ctrl")
    arrow(f"M920,892 V{HW_Y - 1}")
    label(912, 906, "CDC IN", side="left")
    arrow(f"M984,{HW_Y} V893", "irq")
    label(992, 906, "TX DONE IRQ", "t-lab-irq", side="right")
    # storage mode panel: three steps
    arrow("M976,232 H991")
    arrow("M1120,232 H1135")
    # host
    arrow(f"M952,{HW_Y + HW_H} V{MAC_Y - 1}")
    arrow(f"M860,{MAC_Y + 32} H813")
    arrow(f"M616,{MAC_Y + 32} H557")
    # storage mode: the card as a drive, over USB; the Mac copies the logs to the decoder
    arrow(f"M1012,{HW_Y + HW_H} V1060 Q1012,1068 1020,1068 H1144 Q1152,1068 1152,1076 V{MAC_Y - 1}")
    arrow(f"M1152,{MAC_Y + MAC_H} V1180 Q1152,1188 1144,1188 H722 Q714,1188 714,1180 V{MAC_Y + MAC_H + 1}")

    # ---- nodes
    node(36, 212, 144, 48, "n-store", "IMU sample", ["imu_raw, gyro_ready"])
    node(36, 296, 144, 84, "b-irq", "TIM6 ISR · 2 kHz",
         ["imu_read_sample()", "SPI1, 1 ms timeout", "raises gyro_ready"], "IRQ")
    node(196, 376, 144, 80, "n-store", "CRSF state", ["channels[16]", "last frame time"])
    node(196, 496, 144, 80, "b-irq", "USART2 RX ISR",
         ["crsf_process_byte()", "sync, CRC8, 16 ch", "re-arm Receive_IT"], "IRQ")
    for i, line in enumerate(["Failsafe runs in", "the loop: a dead", "link stops the", "UART interrupts."]):
        add(f'<text class="t-call" x="204" y="{290 + 18 * i}">{e(line)}</text>')
    for i, line in enumerate(["Armed only: one 64-byte record per cycle,",
                              "2 kHz × 64 B = 128 kB/s, to USB and SD.",
                              "The 1 Hz text line shares the USB stream;",
                              "the decoder finds records by 0xA5C3."]):
        add(f'<text class="t-call" x="864" y="{404 + 19 * i}">{e(line)}</text>')
    for i, line in enumerate(["make sd → 'msc' over CDC → request. The loop,",
                              "disarmed and with the log on the card, sets a",
                              ".noinit flag and resets. Next reset: normal."]):
        add(f'<text class="t-sub" x="856" y="{170 + 14 * i}">{e(line)}</text>')
    node(856, 208, 120, 64, "n", "Tidy logs", ["cut to records", "drop unused"])
    node(992, 208, 128, 64, "n", "USB drive · MSC", ["disk_read/write", "card sectors"])
    node(1136, 208, 100, 64, "n", "Slow blink", ["LED 1 s", "forever"])
    for i, line in enumerate(["No loop, motors or watchdog: nothing can arm.",
                              "The firmware writes nothing while the Mac owns it."]):
        add(f'<text class="t-sub" x="856" y="{296 + 14 * i}">{e(line)}</text>')

    for i, (name, detail) in enumerate(CYCLE + EVERY_PASS):
        y = (ROWS_Y + PASS_Y)[i]
        add(f'<rect class="mask" x="{ROW_X}" y="{y}" width="{ROW_W}" height="{ROW_H}" rx="4"/>')
        add(f'<rect class="r" x="{ROW_X}" y="{y}" width="{ROW_W}" height="{ROW_H}" rx="4"/>')
        num = f"{i + 1:02d}" if i < len(CYCLE) else "··"
        add(f'<text class="t-num" x="{ROW_X + 9}" y="{y + 20}">{num}</text>')
        add(f'<text class="t-name" x="{ROW_X + 32}" y="{y + 21}">{e(name)}</text>')
        add(f'<text class="t-sub" x="{ROW_X + 184}" y="{y + 20}">{e(detail)}</text>')

    node(860, 568, 184, 56, "b-log", "64-byte record", ["blackbox_log(), A5C3", "+ vbat, V × 100 raw"])
    node(860, 772, 184, 120, "n-store", "usb_tx ring · 16 KB", ["whole record or dropped", "512-B staging, tx_busy"])
    node(1060, 500, 184, 56, "n-store", "SD ring · 64 KB", ["AXI SRAM, .sdmmc_buffer", "DTCM is out of DMA reach"])
    node(1060, 608, 184, 72, "b-log", "sdlog writer", ["busy → return at once", "armed: 16-sector batches",
                                                   "disarm: pad, flush tail"])

    node(36, HW_Y, 144, HW_H, "b-hw", "ICM42688-P", ["gyro + accel", "±2000 dps, ±16 g"], "SPI1")
    node(196, HW_Y, 144, HW_H, "b-hw", "ELRS receiver", ["USART2 · CRSF", "420000 baud"], "UART")
    node(356, HW_Y, 212, HW_H, "b-hw", "4 ESCs · PWM 250 Hz",
         ["TIM8 CH2N/3N · M1 M2 · PB0 PB1", "TIM5 CH1/2 · M3 M4 · PA0 PA1"], "TIM")
    node(584, HW_Y, 132, HW_H, "b-hw", "IWDG1", ["50 ms timeout", "frozen in debug"], "WDG")
    node(728, HW_Y, 116, HW_H, "b-hw", "Battery 6S", ["PC0 · ÷11 · ADC1", "INP10, 16-bit"], "ADC")
    node(860, HW_Y, 184, HW_H, "b-hw", "USB OTG FS", ["CDC serial, or", "MSC drive"], "USB")
    node(1060, HW_Y, 184, HW_H, "b-hw", "microSD", ["SDMMC1 · 4-bit · 20 MHz", "LOGnnnn.BIN · 128 MB"], "SD")

    node(860, MAC_Y, 184, MAC_H, "b-mac", "Capture file", ["cat /dev/cu.usbmodem*", "> bb.bin"])
    node(616, MAC_Y, 196, MAC_H, "b-mac", "Decoder", ["tools/blackbox_decode.py", "USB capture or LOG file"])
    node(372, MAC_Y, 184, MAC_H, "b-mac", "CSV", ["--csv out.csv", "one row per record"])
    node(1060, MAC_Y, 184, MAC_H, "b-mac", "fc-firmware SD card", ["drive, storage mode", "copy LOG files off"])

    # ---- legend
    ly = 1228
    add(f'<line class="rule" x1="24" y1="{ly - 14}" x2="{W - 24}" y2="{ly - 14}"/>')
    add(f'<text class="t-col" x="24" y="{ly + 4}">LEGEND</text>')
    x = 108
    for k, text in (("data", "data"), ("ctrl", "control / call"), ("irq", "interrupt")):
        add(f'<path class="a-{k}" d="M{x},{ly} H{x + 32}" marker-end="url(#{root}-m-{k})"/>')
        add(f'<text class="t-leg" x="{x + 40}" y="{ly + 4}">{e(text)}</text>')
        x += 40 + grid4(len(text) * SUB * 0.6) + 24
    x += 24
    for cls, text in [("b-" + g, name) for g, name in GROUP_NAMES] + [("n-store", "shared state")]:
        add(f'<rect class="{cls}" x="{x}" y="{ly - 6}" width="20" height="12" rx="3"/>')
        add(f'<text class="t-leg" x="{x + 28}" y="{ly + 4}">{e(text)}</text>')
        x += 28 + grid4(len(text) * SUB * 0.6) + 20
    add('</g>')
    add('</svg>')
    return "\n".join(out) + "\n"


def html_page(light, dark):
    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Firmware Architecture</title>
<style>
body {{ margin: 0; padding: 2rem 16px; background: #f5f5f5; font-family: {SANS}; }}
.wrap {{ max-width: 1280px; margin: 0 auto; overflow-x: auto; }}
svg {{ display: block; width: 100%; min-width: 1280px; height: auto; }}
#arch-dark {{ display: none; }}
@media (prefers-color-scheme: dark) {{
  body {{ background: #2d3142; }}
  #arch {{ display: none; }}
  #arch-dark {{ display: block; }}
}}
</style>
</head>
<body>
<div class="wrap">
{light}{dark}</div>
</body>
</html>
"""


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", default=os.path.join(here, "..", "assets"), help="folder for the two SVGs")
    ap.add_argument("--html", help="also write one HTML page that follows the system theme")
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    light, dark = build("light"), build("dark")
    for name, svg in (("architecture.svg", light), ("architecture-dark.svg", dark)):
        path = os.path.join(args.out, name)
        with open(path, "w") as f:
            f.write(svg)
        print(f"wrote {os.path.normpath(path)}")
    if args.html:
        os.makedirs(os.path.dirname(os.path.abspath(args.html)), exist_ok=True)
        with open(args.html, "w") as f:
            f.write(html_page(light, dark))
        print(f"wrote {args.html}")


if __name__ == "__main__":
    main()
