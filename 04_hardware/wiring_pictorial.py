"""Draws 04_hardware/wiring_pictorial.png: a picture-style view of the real build.

Run:  python3 04_hardware/wiring_pictorial.py   (needs matplotlib)
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle

OUT = Path(__file__).with_name("wiring_pictorial.png")

RED, BLACK, ORANGE, BLUE, GREEN = "#d62728", "#222222", "#ff7f0e", "#1f77b4", "#2ca02c"
BROWN, SERVO_ORANGE, GREY = "#7b4a1e", "#f39c12", "#888888"

fig, ax = plt.subplots(figsize=(16, 11.5))
ax.set_xlim(0, 160)
ax.set_ylim(0, 115)
ax.set_aspect("equal")
ax.axis("off")


def rbox(x, y, w, h, fc, ec=BLACK, lw=1.5, r=0.8, z=1):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={r}",
                                fc=fc, ec=ec, lw=lw, zorder=z))


def wire(pts, colour, lw=3, z=4):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=colour, lw=lw, solid_capstyle="round",
            solid_joinstyle="round", zorder=z)


def pinhole(x, y, colour="#d4af37", z=5):
    ax.add_patch(Circle((x, y), 0.55, fc=colour, ec=BLACK, lw=0.6, zorder=z))


def step(n, x, y):
    ax.add_patch(Circle((x, y), 1.9, fc="#ffd400", ec=BLACK, lw=1.3, zorder=9))
    ax.text(x, y, str(n), ha="center", va="center", fontsize=11, weight="bold", zorder=10)


ax.text(80, 112, "5-DOF Micro Arm — how to wire it (lab bench power supply)",
        ha="center", fontsize=17, weight="bold")
ax.text(80, 108.6, "Picture view of the real parts. Yellow numbers match the steps at the bottom.",
        ha="center", fontsize=10.5, color=GREY)

# ---------------- Breadboard + Arduino Nano ----------------
rbox(3, 22, 34, 66, "#f5f1e6", ec="#bbb")
for i in range(26):
    for j in (6, 9, 31, 34):
        ax.add_patch(Circle((j, 25 + i * 2.4), 0.3, fc="#ccc", ec="none", zorder=1.5))
rbox(12, 28, 16, 50, "#1d4f91", r=1, z=2)
rbox(17, 77, 6, 4, "#cfcfcf", z=3)                       # mini-USB socket
ax.text(20, 52, "Arduino\nNano", ha="center", va="center", color="white",
        fontsize=12, weight="bold", rotation=90, zorder=3)
nano_right = ["D13", "3V3", "REF", "A0", "A1", "A2", "A3", "A4", "A5",
              "A6", "A7", "5V", "RST", "GND", "VIN"]
nano_y = {}
for i, name in enumerate(nano_right):
    y = 74 - i * 3.1
    nano_y[name] = y
    used = name in ("A4", "A5", "5V", "GND")
    pinhole(26.5, y, "#ffd400" if used else "#d4af37")
    ax.text(25.2, y, name, ha="right", va="center", fontsize=7 if not used else 8,
            color="white", weight="bold" if used else "normal", zorder=6)
for i in range(15):
    pinhole(13.5, 74 - i * 3.1)

# USB cable to laptop
wire([(20, 81), (20, 96)], "#2a6fdb", lw=6)
rbox(9, 96, 22, 8, "#e8e8e8")
ax.text(20, 100, "Laptop USB", ha="center", va="center", fontsize=11, weight="bold")
ax.text(22, 86, "Nano powered\nfrom USB only", fontsize=8.5, style="italic", va="center")

# ---------------- PCA9685 ----------------
PX, PY, PW, PH = 58, 34, 46, 30
rbox(PX, PY, PW, PH, "#1b5fa8", r=1.2, z=2)
ax.text(PX + 20, PY + 4, "PCA9685  16-ch PWM", ha="center", color="white",
        fontsize=11, weight="bold", zorder=3)
# Left 6-pin header
hdr = ["GND", "OE", "SCL", "SDA", "VCC", "V+"]
hdr_y = {}
for i, name in enumerate(hdr):
    y = PY + PH - 5 - i * 3.6
    hdr_y[name] = y
    pinhole(PX + 1.8, y)
    ax.text(PX + 3.3, y, name, va="center", fontsize=8.5, color="white",
            weight="bold", zorder=6)

# Green servo-power screw terminal + capacitor
rbox(72, PY + PH - 0.5, 12, 5.5, "#2e9b4f", z=3)
for x, lbl in ((75, "V+"), (81, "GND")):
    ax.add_patch(Circle((x, PY + PH + 2.3), 1.4, fc="#c0c0c0", ec=BLACK, lw=1, zorder=4))
    ax.plot([x - 0.9, x + 0.9], [PY + PH + 2.3] * 2, color=BLACK, lw=1, zorder=5)
    ax.text(x, PY + PH - 2.2, lbl, ha="center", fontsize=8.5, color="white",
            weight="bold", zorder=5)
rbox(86.5, PY + PH - 6, 4, 6, "#111", r=1.5, z=3)          # capacitor
ax.add_patch(Rectangle((86.5, PY + PH - 6), 1, 6, fc="#9ab", ec="none", zorder=4))
ax.text(88.5, PY + PH - 8.5, "capacitor\n(fitted)", ha="center", va="top",
        fontsize=7.5, color="white", zorder=5)

# Servo headers ch0-4: three pins each
servos = ["Base", "Swing", "Arm One", "Arm Two", "Gripper"]
ch_y = []
for ch in range(5):
    y = PY + PH - 6 - ch * 5
    ch_y.append(y)
    for k, c in enumerate(("#ffd400", RED, "#333")):         # PWM, V+, GND
        pinhole(PX + PW - 7 + k * 2.4, y, c)
    ax.text(PX + PW - 8.6, y, f"CH{ch}", ha="right", va="center", fontsize=8.5,
            color="white", weight="bold", zorder=6)
ax.text(PX + PW - 4.6, PY + PH - 2.2, "PWM V+ GND", ha="center", fontsize=6.5,
        color="white", zorder=6)

# ---------------- Nano -> PCA9685 jumpers ----------------
jumpers = [("GND", "GND", BLACK, 52), ("A5", "SCL", GREEN, 49),
           ("A4", "SDA", BLUE, 46), ("5V", "VCC", ORANGE, 43)]
for nano_pin, pca_pin, col, xv in jumpers:
    y1, y2 = nano_y[nano_pin], hdr_y[pca_pin]
    wire([(26.5, y1), (xv, y1), (xv, y2), (PX + 1.8, y2)], col, lw=2.6)
# V+ header pin: leave empty
vy = hdr_y["V+"]
ax.plot([PX - 3.5, PX - 0.5], [vy - 1.5, vy + 1.5], color=RED, lw=3, zorder=8)
ax.plot([PX - 3.5, PX - 0.5], [vy + 1.5, vy - 1.5], color=RED, lw=3, zorder=8)
ax.text(PX + 1, PY - 3, "header V+ pin: NO wire", ha="left", va="center", color=RED,
        fontsize=8.5, weight="bold")

# ---------------- Servos ----------------
for ch, (y, name) in enumerate(zip(ch_y, servos)):
    sy = 60 - ch * 9
    x0 = PX + PW - 7
    for k, c in enumerate((SERVO_ORANGE, RED, BROWN)):
        dy = (k - 1) * 0.55
        wire([(x0 + k * 2.4, y), (x0 + k * 2.4, y + 0.01), (110, y + dy),
              (118, sy + dy), (124, sy + dy)], c, lw=1.8, z=3)
    rbox(124, sy - 3, 15, 6, "#2f7fd6", r=0.6, z=3)
    ax.add_patch(Circle((136, sy), 1.6, fc="white", ec=BLACK, lw=1, zorder=4))
    ax.text(130, sy, "SG90", ha="center", va="center", color="white", fontsize=8,
            weight="bold", zorder=4)
    ax.text(140.5, sy, f"ch{ch}  {name}", va="center", fontsize=10, weight="bold")
ax.text(146, 9, "servo plug: brown = GND\nred = V+, orange = PWM",
        ha="center", fontsize=9, style="italic")

# ---------------- Lab bench power supply ----------------
BX, BY = 112, 78
rbox(BX, BY, 40, 24, "#dcdcdc", lw=2)
ax.text(BX + 20, BY + 21, "LAB BENCH POWER SUPPLY", ha="center", fontsize=9.5, weight="bold")
rbox(BX + 3, BY + 9, 22, 9.5, "#102010", r=0.5, z=2)
ax.text(BX + 14, BY + 15.6, "5.00 V", ha="center", va="center", color="#5f5",
        fontsize=13, family="monospace", weight="bold", zorder=3)
ax.text(BX + 14, BY + 11.4, "limit 3.00 A", ha="center", va="center", color="#5f5",
        fontsize=8.5, family="monospace", zorder=3)
rbox(BX + 28, BY + 12, 9, 4.5, "#ffcc00", r=0.6, z=2)
ax.text(BX + 32.5, BY + 14.25, "OUTPUT", ha="center", va="center", fontsize=7.5,
        weight="bold", zorder=3)
ax.text(BX + 32.5, BY + 7.5, "on/off =\nyour switch", ha="center", va="center", fontsize=7.5,
        style="italic")
# Binding posts
ax.add_patch(Circle((BX + 8, BY + 4), 2, fc=RED, ec=BLACK, lw=1.2, zorder=7))
ax.add_patch(Circle((BX + 16, BY + 4), 2, fc=BLACK, ec=BLACK, lw=1.2, zorder=7))
ax.text(BX + 8, BY + 4, "+", color="white", ha="center", va="center", fontsize=12,
        weight="bold", zorder=8)
ax.text(BX + 16, BY + 4, "−", color="white", ha="center", va="center", fontsize=12,
        weight="bold", zorder=8)

# Power leads to the green terminal
wire([(BX + 8, BY + 2), (BX + 8, 73), (75, 73), (75, PY + PH + 2.3)], RED, lw=4.5, z=6)
wire([(BX + 16, BY + 2), (BX + 16, 70), (81, 70), (81, PY + PH + 2.3)], BLACK, lw=4.5, z=6)
ax.text(96, 73.6, "red lead  + → V+", color=RED, fontsize=9.5, weight="bold", ha="center")
ax.text(96, 67.3, "black lead  − → GND", color=BLACK, fontsize=9.5, weight="bold",
        ha="center")
ax.text(BX + 26, BY - 4.5, "use banana-to-fork or\nbanana-to-croc leads",
        ha="left", fontsize=8, style="italic", color=GREY)

# ---------------- Step markers ----------------
step(1, BX + 3.5, BY + 13.5)      # set PSU
step(2, 78, 77)                   # power leads
step(3, PX - 2.5, PY - 3)       # V+ empty
step(4, 47.5, 62)                 # jumpers
step(5, 116, 66)                  # servos
step(6, 34, 100)                   # order

steps = (
    "1  Set the bench supply to 5.0 V with a 3.0 A current limit, OUTPUT OFF. Check the display before connecting anything.\n"
    "2  Red lead from + to the green terminal V+, black lead from − to the green terminal GND. Tighten the screws; tug-test.\n"
    "3  Leave the V+ pin on the 6-pin header EMPTY. Servo power enters only through the green terminal.\n"
    "4  Four jumpers Nano → header: GND→GND, A5→SCL, A4→SDA, 5V→VCC. This also shares ground with the supply.\n"
    "5  Servos on ch0–4 (Base, Swing, Arm One, Arm Two, Gripper), brown wire on the GND pin. Label each lead.\n"
    "6  Power-up order: USB into Nano → upload code → OUTPUT on. Switch OUTPUT off before uploading or rewiring.\n"
    "   Multimeter first: no short between V+ and GND (power off); then +4.9…5.2 V at the terminal with OUTPUT on."
)
ax.text(2, 0.5, steps, fontsize=9.3, va="bottom", ha="left", family="monospace",
        bbox=dict(boxstyle="round,pad=0.6", fc="#fffbe6", ec="#d4b000"))

fig.savefig(OUT, dpi=150, bbox_inches="tight", facecolor="white")
print(f"wrote {OUT}")
