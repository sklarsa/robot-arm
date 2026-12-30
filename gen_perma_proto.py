#!/usr/bin/env python3
"""Generate a publication-grade full-size Perma-Proto (#1606) wiring diagram
for robot-arm (Waveshare ESP32-C6-DEV-KIT-N8 + 4 servos + 4 pot-wiper dividers).

Exact Adafruit #1606 silkscreen (verified from official Eagle .brd, cols 1->60 L->R):
  Top outer rail:  (-) BLUE  (GND)   [60 continuous holes, cols 1..60]
  Top inner rail:  (+) RED   (+5V)   [60 continuous holes, cols 1..60]
  Top half rows:   J, I, H, G, F     (J near top rails, F near center trench)
  Center trench:   3 mounting holes  (cols 1, 30/31, 60)
  Bottom half:     E, D, C, B, A     (E near center trench, A near bottom rails)
  Bottom inner:    (-) BLUE  (GND)   [60 continuous holes, cols 1..60]
  Bottom outer:    (+) RED   (+5V)   [60 continuous holes, cols 1..60 — UNUSED]
"""

import subprocess
from pathlib import Path

OUT_SVG = Path("/home/steven/.gemini/antigravity-cli/brain/dae612a6-9029-40de-b3cc-4ed1e867aa71/scratch/perma_proto_wiring.svg")
OUT_PNG = Path("/home/steven/source/github/robot-arm/renders/perma_proto_wiring.png")

W = 2440
H = 1340

# Grid geometry for 60 columns
PITCH = 34.0
X0 = 225.0

# Vertical row centers (EXACT Adafruit #1606 order: top outer (-), top inner (+), J..F, trench, E..A, bot inner (-), bot outer (+))
Y_TOP_MINUS = 240.0                       # Top OUTER rail = (-) BLUE (GND)
Y_TOP_PLUS  = Y_TOP_MINUS + PITCH         # 274: Top INNER rail = (+) RED (+5V)
Y_J = Y_TOP_PLUS + 54.0                   # 328
Y_I = Y_J + PITCH                         # 362
Y_H = Y_I + PITCH                         # 396
Y_G = Y_H + PITCH                         # 430
Y_F = Y_G + PITCH                         # 464
# Center trench
Y_E = Y_F + 3.4 * PITCH                   # 579.6
Y_D = Y_E + PITCH                         # 613.6
Y_C = Y_D + PITCH                         # 647.6
Y_B = Y_C + PITCH                         # 681.6
Y_A = Y_B + PITCH                         # 715.6
Y_BOT_MINUS = Y_A + 54.0                  # 769.6: Bottom INNER rail = (-) BLUE (GND)
Y_BOT_PLUS  = Y_BOT_MINUS + PITCH         # 803.6: Bottom OUTER rail = (+) RED (+5V, unused)

ROW_Y = {
    "-t": Y_TOP_MINUS,
    "+t": Y_TOP_PLUS,
    "J": Y_J, "I": Y_I, "H": Y_H, "G": Y_G, "F": Y_F,
    "E": Y_E, "D": Y_D, "C": Y_C, "B": Y_B, "A": Y_A,
    "-b": Y_BOT_MINUS,
    "+b": Y_BOT_PLUS,
}

def cx(col: float) -> float:
    return X0 + (col - 1.0) * PITCH

def cy(row: str) -> float:
    return ROW_Y[row]

# Real Adafruit #1606 has all 60 continuous rail holes (Cols 1..60)
RAIL_COLS = list(range(1, 61))

# Verified directly from official Waveshare ESP32-C6-DEV-KIT-N8 schematic PDF & board photo
# Orientation: Wi-Fi antenna LEFT (Col 44), USB-C RIGHT (Col 59)
J3_TOP = [
    "GND", "TX/16", "RX/17", "15", "23", "22",
    "GP21", "GP20", "GP19", "GP18", "BOOT/9", "GND",
    "13/D+", "12/D-", "GND", "NC",
]
J1_BOT = [
    "3V3", "RST", "4", "5", "6", "7",
    "GP0", "GP1", "8/RGB", "10", "11", "GP2",
    "GP3", "5V*", "GND", "NC",
]

C_BG       = "#0f172a"
C_PCB      = "#143d29"
C_PCB_EDGE = "#1e563b"
C_PAD      = "#e5b84b"
C_HOLE     = "#0b1f15"
C_SILK     = "#cbd5e1"
C_RED      = "#ef4444"
C_BASE     = "#f97316"
C_SHLDR    = "#eab308"
C_ELBOW    = "#06b6d4"
C_GRIP     = "#22c55e"

parts = []
def add(s: str):
    parts.append(s)

def polyline(pts, color, width=6.0, outline="#0a0f1a", outline_extra=3.0, dash=None):
    pstr = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
    dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
    if outline:
        add(f'<polyline points="{pstr}" fill="none" stroke="{outline}" stroke-width="{width + outline_extra:.1f}" stroke-linecap="round" stroke-linejoin="round"{dash_attr}/>')
    add(f'<polyline points="{pstr}" fill="none" stroke="{color}" stroke-width="{width:.1f}" stroke-linecap="round" stroke-linejoin="round"{dash_attr}/>')

def solder_dot(x, y, color="#e2e8f0", r=6.0):
    add(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r:.1f}" fill="{color}" stroke="#0f172a" stroke-width="1.8"/>')

def resistor_horiz(col1, col2, row, label="10kΩ"):
    x1, y = cx(col1), cy(row)
    x2 = cx(col2)
    xm = (x1 + x2) / 2.0
    bw, bh = 54.0, 18.0
    add(f'<line x1="{x1:.1f}" y1="{y:.1f}" x2="{x2:.1f}" y2="{y:.1f}" stroke="#cbd5e1" stroke-width="4.5" stroke-linecap="round"/>')
    solder_dot(x1, y)
    solder_dot(x2, y)
    add(f'<rect x="{xm - bw/2:.1f}" y="{y - bh/2:.1f}" width="{bw:.1f}" height="{bh:.1f}" rx="6" fill="#d6b483" stroke="#5c4324" stroke-width="2"/>')
    for dx, bc in [(-17, "#7c2d12"), (-7, "#111827"), (3, "#ea580c"), (16, "#eab308")]:
        add(f'<rect x="{xm + dx - 2.5:.1f}" y="{y - bh/2 + 1:.1f}" width="5" height="{bh - 2:.1f}" fill="{bc}"/>')
    if label:
        add(f'<text x="{xm:.1f}" y="{y - bh/2 - 4:.1f}" text-anchor="middle" font-size="11" font-weight="700" fill="#fde68a">{label}</text>')

def resistor_vert(col, row1, row2):
    x, y1, y2 = cx(col), cy(row1), cy(row2)
    ym = (y1 + y2) / 2.0
    bw, bh = 16.0, 30.0
    add(f'<line x1="{x:.1f}" y1="{y1:.1f}" x2="{x:.1f}" y2="{y2:.1f}" stroke="#cbd5e1" stroke-width="4.5" stroke-linecap="round"/>')
    solder_dot(x, y1)
    solder_dot(x, y2)
    add(f'<rect x="{x - bw/2:.1f}" y="{ym - bh/2:.1f}" width="{bw:.1f}" height="{bh:.1f}" rx="5" fill="#d6b483" stroke="#5c4324" stroke-width="2"/>')
    for dy, bc in [(-9, "#7c2d12"), (-3, "#111827"), (3, "#ea580c"), (10, "#eab308")]:
        add(f'<rect x="{x - bw/2 + 1:.1f}" y="{ym + dy - 1.7:.1f}" width="{bw - 2:.1f}" height="3.4" fill="{bc}"/>')

# Start SVG
add(f'''<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" font-family="DejaVu Sans, Liberation Sans, Arial, sans-serif">
<defs>
  <filter id="shadow" x="-5%" y="-5%" width="110%" height="110%">
    <feDropShadow dx="0" dy="6" stdDeviation="8" flood-color="#000" flood-opacity="0.45"/>
  </filter>
</defs>
<rect width="{W}" height="{H}" fill="{C_BG}"/>
''')

# Title banner
add(f'''
<text x="60" y="54" font-size="34" font-weight="800" fill="#f8fafc">Robot Arm — Adafruit Full-Size Perma-Proto (#1606) Wiring Diagram</text>
<text x="60" y="86" font-size="18" fill="#94a3b8">Exact #1606 silkscreen (J–F top, E–A bottom · Top outer=−, inner=+)  ·  Direct vertical servo power drops (zero daisy-chains / zero overlaps)</text>
''')

# PCB body
pcb_x = X0 - 65
pcb_y = Y_TOP_MINUS - 58
pcb_w = 59 * PITCH + 130
pcb_h = (Y_BOT_PLUS - Y_TOP_MINUS) + 116
add(f'<rect x="{pcb_x:.1f}" y="{pcb_y:.1f}" width="{pcb_w:.1f}" height="{pcb_h:.1f}" rx="18" fill="{C_PCB}" stroke="{C_PCB_EDGE}" stroke-width="5" filter="url(#shadow)"/>')

# 3 PCB mounting holes in center trench (Cols 1, 30.5, 60)
y_mid = (Y_F + Y_E) / 2.0
for mh_x in (cx(1) - 18, cx(30.5), cx(60) + 18):
    add(f'<circle cx="{mh_x:.1f}" cy="{y_mid:.1f}" r="13" fill="{C_BG}" stroke="#cbd5e1" stroke-width="2.2"/>')

# Silkscreen rail stripes (EXACT Adafruit #1606: top outer blue -, top inner red +, bot inner blue -, bot outer red +)
rail_x1 = cx(0.7)
rail_x2 = cx(60.3)
add(f'<line x1="{rail_x1:.1f}" y1="{Y_TOP_MINUS - 17:.1f}" x2="{rail_x2:.1f}" y2="{Y_TOP_MINUS - 17:.1f}" stroke="#3b82f6" stroke-width="3.5" opacity="0.95"/>')
add(f'<line x1="{rail_x1:.1f}" y1="{Y_TOP_PLUS + 17:.1f}" x2="{rail_x2:.1f}" y2="{Y_TOP_PLUS + 17:.1f}" stroke="#ef4444" stroke-width="3.5" opacity="0.95"/>')
add(f'<line x1="{rail_x1:.1f}" y1="{Y_BOT_MINUS - 17:.1f}" x2="{rail_x2:.1f}" y2="{Y_BOT_MINUS - 17:.1f}" stroke="#3b82f6" stroke-width="3.5" opacity="0.95"/>')
add(f'<line x1="{rail_x1:.1f}" y1="{Y_BOT_PLUS + 17:.1f}" x2="{rail_x2:.1f}" y2="{Y_BOT_PLUS + 17:.1f}" stroke="#ef4444" stroke-width="3.5" opacity="0.35" stroke-dasharray="10,6"/>')

# Center trench divider
add(f'<line x1="{cx(2):.1f}" y1="{y_mid:.1f}" x2="{cx(59):.1f}" y2="{y_mid:.1f}" stroke="#225b3e" stroke-width="2" stroke-dasharray="8,8"/>')
add(f'<text x="{cx(36.5):.1f}" y="{y_mid + 5:.1f}" text-anchor="middle" font-size="12.5" font-weight="700" fill="#4ade80" opacity="0.50" letter-spacing="2.5">CENTER TRENCH</text>')

# Vertical column copper traces
for c in range(1, 61):
    x = cx(c)
    add(f'<line x1="{x:.1f}" y1="{Y_J:.1f}" x2="{x:.1f}" y2="{Y_F:.1f}" stroke="#1f5c3e" stroke-width="8" stroke-linecap="round"/>')
    add(f'<line x1="{x:.1f}" y1="{Y_E:.1f}" x2="{x:.1f}" y2="{Y_A:.1f}" stroke="#1f5c3e" stroke-width="8" stroke-linecap="round"/>')

# Horizontal rail bus traces (all 60 continuous holes)
for ry in [Y_TOP_MINUS, Y_TOP_PLUS, Y_BOT_MINUS, Y_BOT_PLUS]:
    add(f'<line x1="{cx(1):.1f}" y1="{ry:.1f}" x2="{cx(60):.1f}" y2="{ry:.1f}" stroke="#1f5c3e" stroke-width="8" stroke-linecap="round"/>')

# Power rail pads (all 60 cols)
for ry in [Y_TOP_MINUS, Y_TOP_PLUS, Y_BOT_MINUS, Y_BOT_PLUS]:
    for c in RAIL_COLS:
        x = cx(c)
        add(f'<circle cx="{x:.1f}" cy="{ry:.1f}" r="8.0" fill="{C_PAD}"/>')
        add(f'<circle cx="{x:.1f}" cy="{ry:.1f}" r="3.9" fill="{C_HOLE}"/>')

# Bottom + rail "UNUSED" banner
add(f'<rect x="{cx(10):.1f}" y="{Y_BOT_PLUS - 12:.1f}" width="{cx(50)-cx(10):.1f}" height="24" rx="6" fill="#0f172a" fill-opacity="0.90" stroke="#64748b" stroke-width="1.4" stroke-dasharray="6,4"/>')
add(f'<text x="{cx(30):.1f}" y="{Y_BOT_PLUS + 4.5:.1f}" text-anchor="middle" font-size="13" font-weight="800" fill="#cbd5e1" letter-spacing="1.4">LEAVE BOTTOM (+) RAIL COMPLETELY EMPTY / UNUSED</text>')

# 60 x 10 grid pads
for c in range(1, 61):
    x = cx(c)
    for r in ["J", "I", "H", "G", "F", "E", "D", "C", "B", "A"]:
        y = cy(r)
        add(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="8.0" fill="{C_PAD}"/>')
        add(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3.9" fill="{C_HOLE}"/>')

# Column numbers
KEY_COLS = {1, 2, 4, 6, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 25, 30, 35, 40, 44, 50, 51, 52, 53, 55, 56, 57, 58, 59, 60}
for c in range(1, 61):
    x = cx(c)
    is_key = c in KEY_COLS
    col_fill = "#f8fafc" if is_key else "#64748b"
    fw = "700" if is_key else "400"
    fs = "11.5" if is_key else "9.5"
    add(f'<text x="{x:.1f}" y="{Y_J - 18:.1f}" text-anchor="middle" font-size="{fs}" font-weight="{fw}" fill="{col_fill}">{c}</text>')
    add(f'<text x="{x:.1f}" y="{Y_A + 26:.1f}" text-anchor="middle" font-size="{fs}" font-weight="{fw}" fill="{col_fill}">{c}</text>')

# Row labels on left & right edges (EXACT Adafruit #1606!)
ROW_LABELS = [
    ("-t", "−", "#60a5fa"), ("+t", "+", "#f87171"),
    ("J", "J", C_SILK), ("I", "I", C_SILK), ("H", "H", C_SILK), ("G", "G", C_SILK), ("F", "F", C_SILK),
    ("E", "E", C_SILK), ("D", "D", C_SILK), ("C", "C", C_SILK), ("B", "B", C_SILK), ("A", "A", C_SILK),
    ("-b", "−", "#60a5fa"), ("+b", "+", "#f87171"),
]
for key, lbl, clr in ROW_LABELS:
    y = cy(key) + 5
    add(f'<text x="{X0 - 34:.1f}" y="{y:.1f}" text-anchor="middle" font-size="16" font-weight="800" fill="{clr}">{lbl}</text>')
    add(f'<text x="{cx(60) + 34:.1f}" y="{y:.1f}" text-anchor="middle" font-size="16" font-weight="800" fill="{clr}">{lbl}</text>')

# ============================================================================
# 1. BARREL POWER INPUT (Col 2) + 1000uF CAP (Col 4) + STAR GND (Col 6)
# ============================================================================
bx, by = 22, 185
add(f'<rect x="{bx}" y="{by}" width="118" height="122" rx="10" fill="#1e293b" stroke="#ef4444" stroke-width="2.5"/>')
add(f'<text x="{bx+59}" y="{by+24}" text-anchor="middle" font-size="14" font-weight="800" fill="#fca5a5">5V 6A BRICK</text>')
add(f'<text x="{bx+59}" y="{by+42}" text-anchor="middle" font-size="11.5" fill="#cbd5e1">Barrel Screw</text>')
add(f'<text x="{bx+59}" y="{by+57}" text-anchor="middle" font-size="11.5" fill="#cbd5e1">Terminal</text>')
add(f'<text x="{bx+59}" y="{by+80}" text-anchor="middle" font-size="13" font-weight="800" fill="#93c5fd">(−) BLK</text>')
add(f'<text x="{bx+59}" y="{by+108}" text-anchor="middle" font-size="13" font-weight="800" fill="#ef4444">(+) RED</text>')

# Barrel (-) -> Top OUTER (-) blue rail (Col 2)
polyline([(bx + 118, Y_TOP_MINUS), (cx(2), Y_TOP_MINUS)], "#334155", width=8.5, outline="#cbd5e1", outline_extra=2.2)
solder_dot(cx(2), Y_TOP_MINUS, "#cbd5e1", 7.5)
# Barrel (+) -> Top INNER (+) red rail (Col 2)
polyline([(bx + 118, Y_TOP_PLUS), (cx(2), Y_TOP_PLUS)], C_RED, width=8.5)
solder_dot(cx(2), Y_TOP_PLUS, C_RED, 7.5)

# 1000uF Cap at Col 4: striped (-) on TOP OUTER blue rail, long (+) on TOP INNER red rail!
cap_x = cx(4)
cap_y = (Y_TOP_MINUS + Y_TOP_PLUS) / 2.0
add(f'<line x1="{cap_x:.1f}" y1="{Y_TOP_MINUS:.1f}" x2="{cap_x:.1f}" y2="{Y_TOP_PLUS:.1f}" stroke="#e2e8f0" stroke-width="4"/>')
add(f'<circle cx="{cap_x:.1f}" cy="{cap_y:.1f}" r="22" fill="#1d4ed8" stroke="#93c5fd" stroke-width="2.5"/>')
add(f'<path d="M {cap_x - 16:.1f} {cap_y - 13:.1f} A 22 22 0 0 1 {cap_x + 16:.1f} {cap_y - 13:.1f} Z" fill="#f8fafc"/>')
add(f'<text x="{cap_x:.1f}" y="{cap_y + 9:.1f}" text-anchor="middle" font-size="11" font-weight="800" fill="#fff">1000µF</text>')
solder_dot(cap_x, Y_TOP_MINUS, "#f8fafc", 5.5)
solder_dot(cap_x, Y_TOP_PLUS, "#f8fafc", 5.5)
add(f'<rect x="{cap_x - 74:.1f}" y="{pcb_y - 38:.1f}" width="148" height="28" rx="6" fill="#1e293b" stroke="#60a5fa" stroke-width="1.8"/>')
add(f'<text x="{cap_x:.1f}" y="{pcb_y - 19:.1f}" text-anchor="middle" font-size="11.5" font-weight="800" fill="#93c5fd">1000µF: −top / +in</text>')
add(f'<line x1="{cap_x:.1f}" y1="{pcb_y - 10:.1f}" x2="{cap_x:.1f}" y2="{Y_TOP_MINUS - 22:.1f}" stroke="#60a5fa" stroke-width="1.5" stroke-dasharray="3,3"/>')

# Star GND wire at Col 6: Top OUTER (-) blue rail -> Bottom INNER (-) blue rail (insulated 20-22 AWG)
polyline([(cx(6), Y_TOP_MINUS), (cx(6), Y_BOT_MINUS)], "#334155", width=7.0, outline="#cbd5e1", outline_extra=2.2)
solder_dot(cx(6), Y_TOP_MINUS, "#cbd5e1", 6.5)
solder_dot(cx(6), Y_BOT_MINUS, "#cbd5e1", 6.5)
add(f'<rect x="{cx(6) - 42:.1f}" y="{y_mid - 13:.1f}" width="84" height="26" rx="6" fill="#0f172a" stroke="#94a3b8" stroke-width="1.6"/>')
add(f'<text x="{cx(6):.1f}" y="{y_mid + 4.5:.1f}" text-anchor="middle" font-size="12" font-weight="800" fill="#e2e8f0">STAR GND</text>')

# ============================================================================
# 2. TOP HALF: DIRECT VERTICAL SERVO POWER DROPS (ZERO DAISY-CHAINS / ZERO OVERLAPS!)
# ============================================================================
# 4x Black GND vertical drops: Cols 8, 12, 16, 20 row J -> Top OUTER (-) blue rail (insulated 20-22 AWG)
for c in (8, 12, 16, 20):
    polyline([(cx(c), cy("J")), (cx(c), Y_TOP_MINUS)], "#334155", width=6.5, outline="#cbd5e1", outline_extra=2.2)
    solder_dot(cx(c), cy("J"), "#e2e8f0", 5.5)
    solder_dot(cx(c), Y_TOP_MINUS, "#e2e8f0", 5.5)

# 4x Red +5V short vertical drops: Cols 9, 13, 17, 21 row J -> Top INNER (+) red rail (20-22 AWG)
for c in (9, 13, 17, 21):
    polyline([(cx(c), cy("J")), (cx(c), Y_TOP_PLUS)], C_RED, width=6.5)
    solder_dot(cx(c), cy("J"), "#fca5a5", 5.5)
    solder_dot(cx(c), Y_TOP_PLUS, "#fca5a5", 5.5)

# 15-pin Male Header Strip on row G (Cols 8..22)
hx1 = cx(8) - 15
hx2 = cx(22) + 15
hy = cy("G")
add(f'<rect x="{hx1:.1f}" y="{hy - 13:.1f}" width="{hx2 - hx1:.1f}" height="26" rx="4" fill="#0f172a" stroke="#64748b" stroke-width="2"/>')

PULL_COLS = {11, 15, 19}
PIN_ROLES = {}
for start_col in [8, 12, 16, 20]:
    PIN_ROLES[start_col]     = ("B", "#d97706")
    PIN_ROLES[start_col + 1] = ("R", "#f87171")
    PIN_ROLES[start_col + 2] = ("O", "#fb923c")

for c in range(8, 23):
    x = cx(c)
    if c in PULL_COLS:
        add(f'<line x1="{x-6:.1f}" y1="{hy-6:.1f}" x2="{x+6:.1f}" y2="{hy+6:.1f}" stroke="#ef4444" stroke-width="2.5"/>')
        add(f'<line x1="{x+6:.1f}" y1="{hy-6:.1f}" x2="{x-6:.1f}" y2="{hy+6:.1f}" stroke="#ef4444" stroke-width="2.5"/>')
    else:
        lbl, pcol = PIN_ROLES[c]
        add(f'<rect x="{x-5:.1f}" y="{hy-5:.1f}" width="10" height="10" fill="#facc15" stroke="#713f12" stroke-width="1.2"/>')
        add(f'<text x="{x:.1f}" y="{hy - 15:.1f}" text-anchor="middle" font-size="10.5" font-weight="800" fill="{pcol}">{lbl}</text>')

SERVOS = [
    (8, 10, "BASE (J0)", C_BASE),
    (12, 14, "SHOULDER (J1)", C_SHLDR),
    (16, 18, "ELBOW (J2)", C_ELBOW),
    (20, 22, "GRIPPER (J3)", C_GRIP),
]
for c1, c2, name, scol in SERVOS:
    xm = (cx(c1) + cx(c2)) / 2.0
    add(f'<rect x="{cx(c1)-13:.1f}" y="{pcb_y - 38:.1f}" width="{cx(c2)-cx(c1)+26:.1f}" height="28" rx="6" fill="#1e293b" stroke="{scol}" stroke-width="2"/>')
    add(f'<text x="{xm:.1f}" y="{pcb_y - 19:.1f}" text-anchor="middle" font-size="12" font-weight="800" fill="{scol}">{name}</text>')
    add(f'<line x1="{xm:.1f}" y1="{pcb_y - 10:.1f}" x2="{xm:.1f}" y2="{Y_TOP_MINUS - 22:.1f}" stroke="{scol}" stroke-width="1.5" stroke-dasharray="3,3"/>')

add(f'<text x="{cx(15):.1f}" y="{pcb_y - 48:.1f}" text-anchor="middle" font-size="13.5" font-weight="700" fill="#f8fafc">1× Unbroken 15-Pin Male Header (row G, Cols 8–22) — pull pins 4, 8, 12 (Cols 11, 15, 19) · B=GND R=+5V O=PWM</text>')

# ============================================================================
# 3. TOP HALF: 4 PWM SIGNAL WIRES (rows F -> J/H/G/F into ESP32)
# ============================================================================
# Base (Col 10F -> 53J, GPIO18)
polyline([
    (cx(10), cy("F")), (cx(10), Y_F + 20), (cx(25), Y_F + 20),
    (cx(25), cy("J")), (cx(53), cy("J"))
], C_BASE, width=5.5)
solder_dot(cx(10), cy("F"), C_BASE, 5.5)
solder_dot(cx(53), cy("J"), C_BASE, 5.5)

# Shoulder (Col 14F -> 52H, GPIO19)
polyline([
    (cx(14), cy("F")), (cx(14), Y_F + 31), (cx(26.2), Y_F + 31),
    (cx(26.2), cy("H")), (cx(52), cy("H"))
], C_SHLDR, width=5.5)
solder_dot(cx(14), cy("F"), C_SHLDR, 5.5)
solder_dot(cx(52), cy("H"), C_SHLDR, 5.5)

# Elbow (Col 18F -> 51G, GPIO20)
polyline([
    (cx(18), cy("F")), (cx(18), Y_F + 42), (cx(27.4), Y_F + 42),
    (cx(27.4), cy("G")), (cx(51), cy("G"))
], C_ELBOW, width=5.5)
solder_dot(cx(18), cy("F"), C_ELBOW, 5.5)
solder_dot(cx(51), cy("G"), C_ELBOW, 5.5)

# Gripper (Col 22F -> 50F, GPIO21)
polyline([(cx(22), cy("F")), (cx(50), cy("F"))], C_GRIP, width=5.5)
solder_dot(cx(22), cy("F"), C_GRIP, 5.5)
solder_dot(cx(50), cy("F"), C_GRIP, 5.5)

# Highway labels (top)
for row_k, txt, clr in [
    ("J", "Base PWM → GP18 (53J)", C_BASE),
    ("H", "Shoulder PWM → GP19 (52H)", C_SHLDR),
    ("G", "Elbow PWM → GP20 (51G)", C_ELBOW),
    ("F", "Gripper PWM → GP21 (50F)", C_GRIP),
]:
    lx = cx(35.5)
    ly = cy(row_k)
    add(f'<rect x="{lx - 98:.1f}" y="{ly - 10:.1f}" width="196" height="20" rx="4" fill="#0f172a" opacity="0.93" stroke="{clr}" stroke-width="1.3"/>')
    add(f'<text x="{lx:.1f}" y="{ly + 4:.1f}" text-anchor="middle" font-size="11.5" font-weight="700" fill="{clr}">{txt}</text>')

# ============================================================================
# 4. BOTTOM HALF: UNCUT 16-PIN FEMALE WIPER HEADER (Cols 8-23, row E) + 8x 10k DIVIDERS
# ============================================================================
fx1 = cx(8) - 15
fx2 = cx(23) + 15
fy = cy("E")
add(f'<rect x="{fx1:.1f}" y="{fy - 13:.1f}" width="{fx2 - fx1:.1f}" height="26" rx="4" fill="#0f172a" stroke="#94a3b8" stroke-width="2"/>')

WIPER_SOCKETS = {8: ("W0", C_BASE), 12: ("W1", C_SHLDR), 16: ("W2", C_ELBOW), 20: ("W3", C_GRIP)}
TEST_SOCKETS  = {11, 15, 19, 23}
for c in range(8, 24):
    x = cx(c)
    if c in WIPER_SOCKETS:
        wlbl, wcol = WIPER_SOCKETS[c]
        add(f'<rect x="{x-7:.1f}" y="{fy-7:.1f}" width="14" height="14" rx="2" fill="{wcol}" stroke="#0f172a" stroke-width="1.5"/>')
        add(f'<text x="{x:.1f}" y="{fy - 17:.1f}" text-anchor="middle" font-size="12" font-weight="800" fill="{wcol}">{wlbl}</text>')
    elif c in TEST_SOCKETS:
        add(f'<rect x="{x-5:.1f}" y="{fy-5:.1f}" width="10" height="10" rx="1.5" fill="#334155" stroke="#64748b" stroke-width="1.2"/>')
        add(f'<text x="{x:.1f}" y="{fy - 17:.1f}" text-anchor="middle" font-size="10" font-weight="700" fill="#94a3b8">M{(c-11)//4}</text>')
    else:
        add(f'<rect x="{x-4.5:.1f}" y="{fy-4.5:.1f}" width="9" height="9" rx="1" fill="#1e293b" stroke="#475569" stroke-width="1"/>')

add(f'<rect x="{cx(15.5) - 255:.1f}" y="{fy - 52:.1f}" width="510" height="22" rx="5" fill="#0f172a" fill-opacity="0.90" stroke="#475569" stroke-width="1.2"/>')
add(f'<text x="{cx(15.5):.1f}" y="{fy - 37:.1f}" text-anchor="middle" font-size="12" font-weight="700" fill="#e2e8f0">1× Uncut 16-Pin Female Strip (row E, Cols 8–23) — plug wipers in W0–W3</text>')

# 4x horizontal top 10k resistors (row D)
for c1, c2 in [(8, 11), (12, 15), (16, 19), (20, 23)]:
    resistor_horiz(c1, c2, "D", "10kΩ")

# 4x vertical bottom 10k resistors -> straight down from row A to Bottom INNER (-) blue rail (all 60 rail holes exist!)
for c in (11, 15, 19, 23):
    resistor_vert(c, "A", "-b")

add(f'<text x="{cx(16.5):.1f}" y="{Y_BOT_PLUS + 46:.1f}" text-anchor="middle" font-size="13" font-weight="700" fill="#fde68a">4× Bottom 10kΩ resistors (upright, straight down): Cols 11, 15, 19, 23 row A → Bottom (−) BLUE rail</text>')

# ============================================================================
# 5. BOTTOM HALF: 4 ADC FEEDBACK WIRES (row C -> E/D/C/A into ESP32)
# ============================================================================
# Base ADC (11C -> 50E, GPIO0)
polyline([
    (cx(11), cy("C")), (cx(11), Y_C + 14), (cx(25), Y_C + 14),
    (cx(25), cy("E")), (cx(50), cy("E"))
], C_BASE, width=5.5)
solder_dot(cx(11), cy("C"), C_BASE, 5.5)
solder_dot(cx(50), cy("E"), C_BASE, 5.5)

# Shoulder ADC (15C -> 51D, GPIO1)
polyline([
    (cx(15), cy("C")), (cx(15), Y_B - 8), (cx(26.2), Y_B - 8),
    (cx(26.2), cy("D")), (cx(51), cy("D"))
], C_SHLDR, width=5.5)
solder_dot(cx(15), cy("C"), C_SHLDR, 5.5)
solder_dot(cx(51), cy("D"), C_SHLDR, 5.5)

# Elbow ADC (19C -> 55C, GPIO2)
polyline([(cx(19), cy("C")), (cx(55), cy("C"))], C_ELBOW, width=5.5)
solder_dot(cx(19), cy("C"), C_ELBOW, 5.5)
solder_dot(cx(55), cy("C"), C_ELBOW, 5.5)

# Gripper ADC (23C -> 56A, GPIO3)
polyline([
    (cx(23), cy("C")), (cx(23), cy("B")), (cx(27.4), cy("B")),
    (cx(27.4), cy("A")), (cx(56), cy("A"))
], C_GRIP, width=5.5)
solder_dot(cx(23), cy("C"), C_GRIP, 5.5)
solder_dot(cx(56), cy("A"), C_GRIP, 5.5)

# Highway labels (bottom)
for row_k, txt, clr in [
    ("E", "Base ADC → GP0 (50E)", C_BASE),
    ("D", "Shoulder ADC → GP1 (51D)", C_SHLDR),
    ("C", "Elbow ADC → GP2 (55C)", C_ELBOW),
    ("A", "Gripper ADC → GP3 (56A)", C_GRIP),
]:
    lx = cx(35.5)
    ly = cy(row_k)
    add(f'<rect x="{lx - 98:.1f}" y="{ly - 10:.1f}" width="196" height="20" rx="4" fill="#0f172a" opacity="0.93" stroke="{clr}" stroke-width="1.3"/>')
    add(f'<text x="{lx:.1f}" y="{ly + 4:.1f}" text-anchor="middle" font-size="11.5" font-weight="700" fill="{clr}">{txt}</text>')

# ESP32 GND wire: Col 58 row A -> Bottom INNER (-) blue rail
polyline([(cx(58), cy("A")), (cx(58), Y_BOT_MINUS)], "#334155", width=7.5, outline="#cbd5e1", outline_extra=2.2)
solder_dot(cx(58), cy("A"), "#e2e8f0", 6.5)
solder_dot(cx(58), Y_BOT_MINUS, "#e2e8f0", 6.5)
add(f'<text x="{cx(57.5):.1f}" y="{Y_BOT_PLUS + 46:.1f}" text-anchor="middle" font-size="13" font-weight="800" fill="#93c5fd">ESP32 GND (58A → Bot −)</text>')

# ============================================================================
# 6. WAVESHARE ESP32-C6-DEV-KIT-N8 (Cols 44..59, Sockets in rows I & B, 0.900" pitch)
# ============================================================================
ex1 = cx(44) - 22
ex2 = cx(59) + 26
ey1 = cy("I") - 15
ey2 = cy("B") + 15

add(f'<rect x="{ex1:.1f}" y="{ey1:.1f}" width="{ex2 - ex1:.1f}" height="{ey2 - ey1:.1f}" rx="12" fill="#0f172a" fill-opacity="0.55" stroke="#38bdf8" stroke-width="3" stroke-dasharray="10,5"/>')

# Antenna graphic on left edge
ant_x = ex1 + 8
ant_y = y_mid - 42
add(f'<rect x="{ant_x:.1f}" y="{ant_y:.1f}" width="60" height="84" rx="6" fill="#1e293b" fill-opacity="0.88" stroke="#64748b" stroke-width="1.8"/>')
add(f'<text x="{ant_x + 30:.1f}" y="{y_mid - 6:.1f}" text-anchor="middle" font-size="11.5" font-weight="800" fill="#94a3b8">Wi-Fi</text>')
add(f'<text x="{ant_x + 30:.1f}" y="{y_mid + 11:.1f}" text-anchor="middle" font-size="11.5" font-weight="800" fill="#94a3b8">ANT</text>')

title_cx = (ant_x + 60 + ex2 - 6) / 2.0
add(f'<text x="{title_cx:.1f}" y="{y_mid - 16:.1f}" text-anchor="middle" font-size="18" font-weight="800" fill="#e0f2fe">Waveshare ESP32-C6-DEV-KIT-N8</text>')
add(f'<text x="{title_cx:.1f}" y="{y_mid + 5:.1f}" text-anchor="middle" font-size="12.5" font-weight="700" fill="#7dd3fc">2×16-pin sockets in rows I &amp; B (Cols 44–59)</text>')
add(f'<text x="{title_cx:.1f}" y="{y_mid + 23:.1f}" text-anchor="middle" font-size="12" font-weight="600" fill="#bae6fd">Solder flat wires BEFORE plugging ESP32 in!</text>')

# USB-C port hanging off right edge
ux = ex2 - 6
uy = y_mid - 32
add(f'<rect x="{ux:.1f}" y="{uy:.1f}" width="92" height="64" rx="8" fill="#334155" stroke="#cbd5e1" stroke-width="2.5"/>')
add(f'<text x="{ux + 46:.1f}" y="{y_mid - 4:.1f}" text-anchor="middle" font-size="15" font-weight="800" fill="#f8fafc">USB-C</text>')
add(f'<text x="{ux + 46:.1f}" y="{y_mid + 14:.1f}" text-anchor="middle" font-size="11" font-weight="700" fill="#38bdf8">ESP32 PWR</text>')
add(f'<text x="{ux + 46:.1f}" y="{y_mid + 26:.1f}" text-anchor="middle" font-size="10.5" fill="#cbd5e1">ONLY</text>')

TOP_ACTIVE = {50: C_GRIP, 51: C_ELBOW, 52: C_SHLDR, 53: C_BASE}
BOT_ACTIVE = {50: C_BASE, 51: C_SHLDR, 55: C_ELBOW, 56: C_GRIP, 58: "#60a5fa"}

for i in range(16):
    c = 44 + i
    x = cx(c)
    t_lbl = J3_TOP[i]
    t_col = TOP_ACTIVE.get(c, "#475569")
    t_txt = TOP_ACTIVE.get(c, "#94a3b8")
    t_fw  = "800" if c in TOP_ACTIVE else "500"
    add(f'<rect x="{x - 8:.1f}" y="{cy("I") - 8:.1f}" width="16" height="16" rx="2.5" fill="#0f172a" stroke="{t_col}" stroke-width="{2.5 if c in TOP_ACTIVE else 1.4}"/>')
    add(f'<circle cx="{x:.1f}" cy="{cy("I"):.1f}" r="3.2" fill="{t_col}"/>')
    add(f'<text x="{x:.1f}" y="{pcb_y - 12:.1f}" text-anchor="start" font-size="12" font-weight="{t_fw}" fill="{t_txt}" transform="rotate(-55 {x:.1f} {pcb_y - 12:.1f})">{t_lbl} ({c})</text>')

    b_lbl = J1_BOT[i]
    is_5v = (c == 57)
    b_col = "#ef4444" if is_5v else BOT_ACTIVE.get(c, "#475569")
    b_txt = "#ef4444" if is_5v else BOT_ACTIVE.get(c, "#94a3b8")
    b_fw  = "800" if (c in BOT_ACTIVE or is_5v) else "500"
    add(f'<rect x="{x - 8:.1f}" y="{cy("B") - 8:.1f}" width="16" height="16" rx="2.5" fill="#0f172a" stroke="{b_col}" stroke-width="{2.5 if (c in BOT_ACTIVE or is_5v) else 1.4}"/>')
    add(f'<circle cx="{x:.1f}" cy="{cy("B"):.1f}" r="3.2" fill="{b_col}"/>')
    if is_5v:
        add(f'<line x1="{x-7:.1f}" y1="{cy("B")-7:.1f}" x2="{x+7:.1f}" y2="{cy("B")+7:.1f}" stroke="#ef4444" stroke-width="2.5"/>')
        add(f'<line x1="{x+7:.1f}" y1="{cy("B")-7:.1f}" x2="{x-7:.1f}" y2="{cy("B")+7:.1f}" stroke="#ef4444" stroke-width="2.5"/>')
    label_txt = "5V — NO WIRE!" if is_5v else f"{b_lbl} ({c})"
    add(f'<text x="{x:.1f}" y="{pcb_y + pcb_h + 18:.1f}" text-anchor="end" font-size="12" font-weight="{b_fw}" fill="{b_txt}" transform="rotate(-55 {x:.1f} {pcb_y + pcb_h + 18:.1f})">{label_txt}</text>')

# ============================================================================
# 7. BOTTOM CARDS
# ============================================================================
fy0 = 1005
card_h = 300

# Card 1: Build Order (x=60..860, w=800)
add(f'<rect x="60" y="{fy0}" width="800" height="{card_h}" rx="12" fill="#1e293b" stroke="#334155" stroke-width="2"/>')
add(f'<text x="84" y="{fy0 + 34}" font-size="19" font-weight="800" fill="#f8fafc">Recommended Solder Order (Zero Fiddling)</text>')
steps = [
    ("1. ESP32 sockets (jig trick):",
     "Plug both 16-pin sockets onto ESP32-C6, drop in Cols 44–59 (rows I &amp; B), tack 4 corners, pull ESP32 off, solder rest."),
    ("2. Unbroken headers:",
     "Pull pins 4, 8, 12 from 15-pin male strip → solder row G (Cols 8–22). Solder uncut 16-pin female strip on row E (Cols 8–23)."),
    ("3. 8× 10kΩ resistors:",
     "4 flat on row D (8→11, 12→15, 16→19, 20→23), then 4 straight upright from row A → Bot (−) blue rail (Cols 11, 15, 19, 23)."),
    ("4. Flat signal wires:",
     "Solder the 4 top PWM wires, 4 bottom ADC wires, and ESP32 GND (58A → Bot −) BEFORE plugging the ESP32 back in."),
    ("5. Direct vertical power drops (20–22 AWG insul.):",
     "4 short red drops (9,13,17,21 J→Top+), 4 black drops (8,12,16,20 J→Top−), Star GND (Col 6), cap (Col 4, −top/+in), barrel (Col 2)."),
]
for idx, (bold, body) in enumerate(steps):
    sy = fy0 + 66 + idx * 45
    add(f'<text x="84" y="{sy}" font-size="13.5" font-weight="800" fill="#38bdf8">{bold}</text>')
    add(f'<text x="84" y="{sy + 18}" font-size="12" fill="#cbd5e1">{body}</text>')

# Card 2: Exact Hole-to-Hole Table (x=885..1735, w=850)
add(f'<rect x="885" y="{fy0}" width="850" height="{card_h}" rx="12" fill="#1e293b" stroke="#334155" stroke-width="2"/>')
add(f'<text x="909" y="{fy0 + 34}" font-size="19" font-weight="800" fill="#f8fafc">Exact Hole-to-Hole Connection Table</text>')
rows_tbl = [
    ("Joint", "Servo Plug (row G)", "PWM Wire (Top)", "Wiper (row E)", "10k/10k Mid", "ADC Wire (Bot)", "#94a3b8"),
    ("Base (J0)", "Cols 8, 9, 10 (B/R/O)", "10F → 53J (GP18)", "Col 8 (W0)", "Col 11A → −11", "11C → 50E (GP0)", C_BASE),
    ("Shoulder (J1)", "Cols 12, 13, 14 (B/R/O)", "14F → 52H (GP19)", "Col 12 (W1)", "Col 15A → −15", "15C → 51D (GP1)", C_SHLDR),
    ("Elbow (J2)", "Cols 16, 17, 18 (B/R/O)", "18F → 51G (GP20)", "Col 16 (W2)", "Col 19A → −19", "19C → 55C (GP2)", C_ELBOW),
    ("Gripper (J3)", "Cols 20, 21, 22 (B/R/O)", "22F → 50F (GP21)", "Col 20 (W3)", "Col 23A → −23", "23C → 56A (GP3)", C_GRIP),
]
cols_x = [909, 1033, 1215, 1375, 1485, 1598]
for r_idx, row_vals in enumerate(rows_tbl):
    ry = fy0 + 68 + r_idx * 34
    clr = row_vals[-1]
    fw = "800" if r_idx == 0 else "700"
    if r_idx > 0:
        add(f'<line x1="905" y1="{ry - 21}" x2="1715" y2="{ry - 21}" stroke="#334155" stroke-width="1"/>')
    for c_idx in range(6):
        c_fill = clr if (r_idx == 0 or c_idx in (0, 2, 5)) else "#e2e8f0"
        add(f'<text x="{cols_x[c_idx]}" y="{ry}" font-size="13" font-weight="{fw}" fill="{c_fill}">{row_vals[c_idx]}</text>')
add(f'<line x1="905" y1="{fy0 + 225}" x2="1715" y2="{fy0 + 225}" stroke="#475569" stroke-width="1.2"/>')
add(f'<text x="909" y="{fy0 + 249}" font-size="11.5" font-weight="700" fill="#fca5a5">+5V (20–22 AWG, Top INNER red rail):  Barrel+ → Top+(2) · Cap+ → Top+(4) · 4 short drops: 9J, 13J, 17J, 21J → Top+</text>')
add(f'<text x="909" y="{fy0 + 271}" font-size="11.5" font-weight="700" fill="#93c5fd">GND (20–22 AWG, Top OUTER blue rail):  Barrel− → Top−(2) · Cap− → Top−(4) · 8J, 12J, 16J, 20J → Top− · Star 6−→6− · 58A→Bot−</text>')

# Card 3: Pre-Power Safety Checks (x=1760..2380, w=620)
add(f'<rect x="1760" y="{fy0}" width="620" height="{card_h}" rx="12" fill="#2a1215" stroke="#ef4444" stroke-width="2.5"/>')
add(f'<text x="1784" y="{fy0 + 34}" font-size="19" font-weight="800" fill="#fca5a5">Pre-Power Safety Checks (ESP32 Out!)</text>')
checks = [
    "1. Continuity: Top (+) INNER red and Top (−) OUTER blue NOT shorted.",
    "2. Isolation: NO ESP32 socket pin beeps to Top (+) inner red rail.",
    "3. Ground: Top (−), Bottom (−), and ESP32 Col 58 all beep together.",
    "4. Capacitor: White stripe (−) on Top OUTER blue (−) rail; + on inner.",
    "5. Live 5V check (ESP32 out): Plug 5V brick in → verify +5.0V on",
    "   all 4 Red pins (Cols 9, 13, 17, 21) and 0V on every ESP32 pin.",
    "6. Orientation: Confirm Waveshare silkscreen matches P2 (top, G→NC)",
    "   &amp; P1 (bot, 3V3→NC) before inserting — USB-C hangs off RIGHT edge.",
]
for idx, line in enumerate(checks):
    cy_t = fy0 + 68 + idx * 27
    add(f'<text x="1784" y="{cy_t}" font-size="12.5" font-weight="600" fill="#fecaca">{line}</text>')

add("</svg>")

OUT_SVG.parent.mkdir(parents=True, exist_ok=True)
OUT_PNG.parent.mkdir(parents=True, exist_ok=True)
OUT_SVG.write_text("\n".join(parts))

subprocess.run(
    ["rsvg-convert", "-w", "2600", str(OUT_SVG), "-o", str(OUT_PNG)],
    check=True,
)
print(f"Wrote {OUT_PNG} ({OUT_PNG.stat().st_size} bytes)")
