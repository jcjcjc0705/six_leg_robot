#!/usr/bin/env python3
"""The whole robot's wiring: each piece of hardware, the connector each link uses and what runs on it.

    python3 docs/wiring.py          -> docs/wiring.png
"""
import os

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

POWER, USB, CAN, ANALOG, UART, GND = '#d62728', '#1f77b4', '#2ca02c', '#ff7f0e', '#9467bd', '#222222'
W, H = 130, 85

fig = plt.figure(figsize=(26, 18), dpi=100)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W)
ax.set_ylim(-5, H)
ax.axis('off')


def box(x0, y0, x1, y1, name, fill='white'):
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor=fill, edgecolor='black', linewidth=1.6,
                           zorder=2))
    ax.text((x0 + x1) / 2, (y0 + y1) / 2, name, ha='center', va='center', fontsize=10.5, zorder=3,
            fontweight='bold', linespacing=1.4)


def wire(points, color, label=None, at=0, dx=0.0, dy=0.3, ha='center'):
    xs, ys = zip(*points)
    ax.plot(xs, ys, color=color, linewidth=2.2, zorder=1, solid_capstyle='butt')
    if label:
        (xa, ya), (xb, yb) = points[at], points[at + 1]
        ax.text((xa + xb) / 2 + dx, (ya + yb) / 2 + dy, label, color=color, fontsize=9, ha=ha, va='bottom',
                zorder=3, linespacing=1.25)


ax.text(W / 2, 83.4, 'six_leg robot: wiring', ha='center', va='center', fontsize=17)
ax.add_patch(Rectangle((1, 78.4), 66, 3.2, fill=False, edgecolor='#cccccc', linewidth=1))
for i, (name, color) in enumerate((('power', POWER), ('GND', GND), ('USB', USB), ('CAN', CAN), ('UART', UART),
                                   ('analog', ANALOG))):
    x = 2.5 + i * 11
    ax.plot([x, x + 3.5], [80, 80], color=color, linewidth=3)
    ax.text(x + 4.2, 80, name, va='center', fontsize=11)

# ------------------------------------------------------------------ power (left)
box(1, 60, 15, 66, 'Battery\n48 V (12S)', fill='#f4f4f4')
box(1, 49, 15, 55, 'Main switch\n+ fuse', fill='#fde3e1')
wire([(8, 60), (8, 55)], POWER, '48 V', dx=0.6, dy=-0.6, ha='left')
wire([(12, 60), (12, 55)], GND, 'GND', dx=0.6, dy=-0.6, ha='left')
ax.add_patch(Rectangle((19, -4.5), 4, 72.5, facecolor='#fde3e1', edgecolor='black', linewidth=1.6, zorder=2))
ax.text(21, 68.6, '48 V bus\n(+ / GND)', ha='center', va='bottom', fontsize=11, fontweight='bold', color=POWER)
wire([(15, 52.5), (19, 52.5)], POWER, '48 V')
wire([(15, 50.5), (19, 50.5)], GND, 'GND', dy=0.1)

box(27, 70, 41, 74, 'PN54 power supply')
box(27, 47, 41, 51, '48→12 V converter')
box(27, 4, 41, 8, '48→24 V converter (left)')
box(27, -3.5, 41, 0.5, '48→24 V converter (right)')
# current on the 48 V side: 48->12 V at its 3 A out; 48->24 V at three 4310 rated (~6 A) and peak (~15 A)
wire([(23, 50), (27, 50)], POWER, '48 V\n≤ 0.8 A', dy=0.2)
for y in (7, -0.5):
    wire([(23, y), (27, y)], POWER, '48 V\n≈ 3.5 A\n(≤ 8.5 A)', dy=0.2)
# common ground: each converter's in − and out − on the bus GND (an isolated module gets them tied)
for y0 in (47, 4, -3.5):
    wire([(23, y0 - 0.8), (39, y0 - 0.8), (39, y0)], GND, 'GND', dx=-6.4, dy=0.05, ha='left')
ax.text(27, 45, "GND: battery −, the 48 V bus GND and every\nconverter's in − and out − tied together",
        color=GND, fontsize=9, ha='left', va='top', linespacing=1.3)

# ------------------------------------------------------------------ computer and the two hubs
box(50, 67, 74, 75, 'ASUS PN54', fill='#b0c4de')
wire([(41, 72), (50, 72)], POWER, '19 V DC')
box(46, 58, 60, 62, 'USB hub')
box(63, 58, 79, 62, 'USB hub')
wire([(53, 67), (53, 62)], USB, 'USB 2.0: USB-A', dx=0.5, dy=-1.8, ha='left')
wire([(71, 67), (71, 62)], USB, 'USB 2.0: USB-A', dx=0.5, dy=-1.8, ha='left')

# the two hubs' own 5 V
box(27, 58, 41, 62, 'USB hub power supply')
wire([(41, 60), (46, 60)], POWER, '5 V, ≥ 1 A', dy=0.2)
wire([(38, 62), (38, 64.8), (78, 64.8), (78, 62)], POWER, '5 V, ≥ 4 A', at=1, dx=4, dy=0.2)

# ------------------------------------------------------------------ sensors (right column, top to bottom)
SX0, SX1 = 108, 128
box(SX0, 72.5, SX1, 75.5, 'camera_front: RealSense D455')
box(SX0, 68, SX1, 71, 'camera_back: RealSense D455')
box(SX0, 63.5, SX1, 66.5, 'ToF DFRobot SEN0581 ×4')
box(SX0, 59, SX1, 62, 'LiDAR YDLIDAR T-mini Plus ×2')
box(SX0, 54.5, SX1, 57.5, 'IMU Yahboom CMP10A')
box(SX0, 50, SX1, 53, 'GPS up: u-blox MAX-M10S')
box(SX0, 45.5, SX1, 48.5, 'GPS down: u-blox MAX-M10S')
box(SX0, 39.5, SX1, 42.5, 'IR Sharp GP2Y0A02YK0F ×6')

wire([(74, 74), (SX0, 74)], USB, 'USB 3: USB-C → USB-C', dx=4)
wire([(74, 69.5), (SX0, 69.5)], USB, 'USB 3: USB-C → USB-C', dx=4)
wire([(79, 61.5), (84, 61.5), (84, 65), (SX0, 65)], USB, 'USB: USB-C ×4', at=2, dx=4)
wire([(79, 60.3), (SX0, 60.3)], USB, 'USB: USB-C ×2 (CP2102 board ← GH1.25-4P)', dx=5)
wire([(56, 58), (56, 56), (SX0, 56)], USB, 'USB (CP2102)', at=1, dx=22)

# ------------------------------------------------------------------ the Arduino Mega: both GPS and the six IR
box(85, 39.5, 97, 53, 'Arduino Mega 2560', fill='#98fb98')
wire([(79, 59), (82, 59), (82, 51.5), (85, 51.5)], USB, 'USB (CH340)', at=1, dx=-0.4, dy=-2, ha='right')
wire([(97, 51.5), (SX0, 51.5)], UART, 'T → RX2 (D17)\nR ← TX2 (D16)', dy=0.2)
wire([(97, 47), (SX0, 47)], UART, 'T → RX1 (D19)\nR ← TX1 (D18)', dy=0.2)
for y in (51.5, 47):
    ax.text(102.5, y - 0.3, 'R: 1.5 kΩ / 2.2 kΩ divider', color=UART, fontsize=9, ha='center', va='top', zorder=3)
    ax.text(102.5, y - 1.0, 'V, G → 5V, GND', color=POWER, fontsize=9, ha='center', va='top', zorder=3)
wire([(97, 41), (SX0, 41)], ANALOG, 'analog: Vo → A0–A5', dy=0.2)
ax.text(102.5, 40.7, 'PH2.0 3P', color=ANALOG, fontsize=9, ha='center', va='top', zorder=3)
ax.text(102.5, 40.0, 'V, G → 5V, GND', color=POWER, fontsize=9, ha='center', va='top', zorder=3)

# 12 V: the grippers
wire([(41, 49), (62, 49), (62, 32.6), (119, 32.6), (119, 31)], POWER, '12 V', at=2, dx=12)

# ------------------------------------------------------------------ limbs: one CAN bus each
ax.text(50.8, 31.6, 'Arms ×2: arm_l, arm_r', fontsize=11, fontweight='bold', va='bottom')
ax.text(47, 19.6, 'Legs ×4: lf, lr, rf, rr', fontsize=11, fontweight='bold', va='bottom')
for y0 in (25, 13):
    box(47, y0, 56, y0 + 6, 'DM USB2CAN')
    box(74, y0, 89, y0 + 6, 'J1, J2, J3\nDM-J10010-2EC ×3')
    box(94, y0, 105, y0 + 6, 'J4\nDM-J4310-2EC')
box(110, 25, 128, 31, 'Gripper\nWHEELTEC MS42DC')
box(60, 13, 70, 19, 'OID-MINI-CAN\nwheel driver')
box(110, 13, 128, 19, 'Hub motor 4"')

wire([(50, 58), (50, 31)], USB, 'USB ×2', dx=0.4, dy=-2, ha='left')
wire([(46, 59), (45.5, 59), (45.5, 16), (47, 16)], USB, 'USB ×4', at=1, dx=0.4, dy=-16, ha='left')

wire([(56, 28), (74, 28)], CAN, 'CAN: GH1.25', dy=0.2)
wire([(89, 28), (94, 28)], CAN, 'CAN:\nXT30(2+2)', dy=0.2)
wire([(105, 28), (110, 28)], CAN, 'CAN:\nXT30(2+2)', dy=0.2)
wire([(56, 16), (60, 16)], CAN, 'CAN', dy=0.2)
wire([(70, 16), (74, 16)], CAN, 'CAN:\nGH1.25', dy=0.2)
wire([(89, 16), (94, 16)], CAN, 'CAN:\nXT30(2+2)', dy=0.2)
wire([(65, 19), (65, 20.6), (119, 20.6), (119, 19)], POWER, '3-phase + Hall', at=1, dx=22)

# 48 V to each limb
wire([(23, 23.5), (81.5, 23.5), (81.5, 25)], POWER, '48 V: XT60 (J1–J3) ≈ 10 A each (rated)', at=0, dx=-12)
wire([(23, 11.5), (81.5, 11.5), (81.5, 13)], POWER, '48 V: XT60 (J1–J3) ≈ 10 A each (rated), wheel driver ≈ 4 A (8 A max)', at=0, dx=-8)
wire([(65, 11.5), (65, 13)], POWER)

# 24 V to the six J4 from below (left converter: lf, lr, arm_l; right: rf, rr, arm_r)
wire([(41, 6), (42.5, 6), (42.5, 9.5), (107.5, 9.5), (107.5, 23), (99.5, 23), (99.5, 25)], POWER,
     '24 V: XT30(2+2)', at=2, dx=5)
wire([(41, -1.5), (42.5, -1.5), (42.5, 6)], POWER)
wire([(99.5, 9.5), (99.5, 13)], POWER)

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'wiring.png')
fig.savefig(out, dpi=100)
print(out)
