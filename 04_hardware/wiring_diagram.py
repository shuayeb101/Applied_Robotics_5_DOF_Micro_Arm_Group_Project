"""Draws 04_hardware/wiring_diagram.png.

Run:  python3 04_hardware/wiring_diagram.py   (needs matplotlib)
Edit the values below if the wiring changes, then re-run and commit both files.
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

OUT = Path(__file__).with_name("wiring_diagram.png")

# Wire colours
RED, BLACK, ORANGE = "#d62728", "#222222", "#ff7f0e"
BLUE, GREEN, PURPLE, GREY = "#1f77b4", "#2ca02c", "#9467bd", "#7f7f7f"

fig, ax = plt.subplots(figsize=(16, 10))
ax.set_xlim(0, 160)
ax.set_ylim(0, 100)
ax.axis("off")


def box(x, y, w, h, title, colour, sub=None):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.4",
                                fc=colour, ec=BLACK, lw=1.5))
    ty = y + h - 2.5 if sub is not None else y + h / 2
    ax.text(x + w / 2, ty, title, ha="center", va="center",
            fontsize=12, weight="bold")
    if sub:
        ax.text(x + w / 2, y + h - 5.5, sub, ha="center", va="center",
                fontsize=8.5, style="italic")


def wire(points, colour, lw=2.5, label=None, lpos=None, ha="center"):
    xs, ys = zip(*points)
    ax.plot(xs, ys, color=colour, lw=lw, solid_capstyle="round", zorder=1)
    if label:
        lx, ly = lpos
        ax.text(lx, ly, label, color=colour, fontsize=9, ha=ha, va="bottom",
                weight="bold")


def pin(x, y, text, side):
    ax.plot(x, y, "o", color=BLACK, ms=5, zorder=3)
    off = -1.2 if side == "right" else 1.2
    ax.text(x + off, y, text, ha="right" if side == "right" else "left",
            va="center", fontsize=9, family="monospace")


ax.text(80, 98, "5-DOF Micro Arm — wiring diagram", ha="center",
        fontsize=17, weight="bold")
ax.text(80, 95, "Arduino Nano + PCA9685 16-channel servo driver, separate 5 V servo supply, shared ground",
        ha="center", fontsize=10.5, color=GREY)
ax.text(80, 92.3, "Picture version: wiring_pictorial.png", ha="center", fontsize=9, color=GREY)

# ---- Laptop --------------------------------------------------------------
box(3, 78, 24, 11, "Laptop", "#e8e8e8", "Python GUI · 115200 baud")

# ---- Arduino Nano --------------------------------------------------------
box(3, 36, 27, 32, "Arduino Nano", "#cfe2f3", "powered from laptop USB")
nano_pins = {"5V": 57, "GND": 52, "A4 (SDA)": 47, "A5 (SCL)": 42}
for name, y in nano_pins.items():
    pin(30, y, name, "right")
wire([(15, 77.6), (15, 68.4)], GREY, lw=4, label="USB (data + 5 V)",
     lpos=(16.5, 72), ha="left")

# ---- PCA9685 -------------------------------------------------------------
box(55, 28, 40, 42, "", "#d9ead3")
ax.text(75, 38, "PCA9685", ha="center", fontsize=14, weight="bold")
ax.text(75, 35, "16-ch PWM servo driver · I2C 0x40", ha="center", fontsize=8.5, style="italic")
pca_logic = {"VCC": 57, "GND": 52, "SDA": 47, "SCL": 42}
for name, y in pca_logic.items():
    pin(55, y, name, "left")

# Logic wiring Nano -> PCA9685
wire([(30, 57), (55, 57)], ORANGE, label="5 V logic", lpos=(42.5, 57.4))
wire([(30, 52), (55, 52)], BLACK, label="GND (shared)", lpos=(42.5, 52.4))
wire([(30, 47), (55, 47)], BLUE, label="SDA", lpos=(42.5, 47.4))
wire([(30, 42), (55, 42)], GREEN, label="SCL", lpos=(42.5, 42.4))

# Servo power screw terminal (top of board)
ax.add_patch(FancyBboxPatch((66, 67.5), 18, 4, boxstyle="round,pad=0.2",
                            fc="#3c78d8", ec=BLACK, lw=1.2, zorder=2))
ax.text(75, 69.5, "V+      GND", ha="center", va="center", fontsize=9,
        color="white", weight="bold", zorder=3)
ax.text(75, 65.5, "servo power terminal", ha="center", fontsize=8,
        style="italic")

# ---- Power adapter + switch ----------------------------------------------
box(122, 76, 30, 16, "Lab bench PSU", "#fce5cd", "set 5.0 V, current limit 3 A")
pin(122, 84, "+5 V", "left")
pin(122, 79, "−  GND", "left")

# On/off switch on the +5 V line
ax.plot([104, 109], [84, 86.5], color=BLACK, lw=2.5)
ax.plot(104, 84, "o", color=BLACK, ms=5)
ax.plot(110, 84, "o", mfc="white", color=BLACK, ms=5)
ax.text(107, 87.5, "PSU OUTPUT on/off", ha="center", fontsize=9, weight="bold")

wire([(122, 84), (110, 84)], RED)
wire([(104, 84), (70, 84), (70, 71.7)], RED, label="+5 V servo power",
     lpos=(87, 84.4))
wire([(122, 79), (80, 79), (80, 71.7)], BLACK, label="GND", lpos=(100, 79.4))

# Bulk capacitor across V+ / GND
ax.plot([70, 74], [76, 76], color=RED, lw=2)
ax.plot([76, 80], [76, 76], color=BLACK, lw=2)
ax.plot([74, 74], [74, 78], color=BLACK, lw=2.5)
ax.plot([76, 76], [74.5, 77.5], color=BLACK, lw=2.5)
ax.text(73.3, 78.0, "+", fontsize=10, weight="bold", ha="center")
ax.text(57, 76, "capacitor fitted\non board (check\nvalue ≥ 470 µF)", fontsize=8,
        ha="center", va="center")
ax.annotate("", xy=(73, 76), xytext=(62, 76),
            arrowprops=dict(arrowstyle="->", color=GREY))

# ---- Servo channels ------------------------------------------------------
servos = [("0", "Base"), ("1", "Swing"), ("2", "Arm One"), ("3", "Arm Two"),
          ("4", "Gripper")]
for i, (ch, joint) in enumerate(servos):
    y = 63 - i * 7
    pin(95, y, f"CH{ch}", "right")
    wire([(95, y), (122, y)], PURPLE, lw=2)
    ax.text(108.5, y + 0.4, "GND · V+ · PWM", fontsize=7.5, color=PURPLE,
            ha="center", va="bottom")
    box(122, y - 2.3, 30, 4.6, f"Servo {ch} — {joint}", "#fff2cc")

# ---- Notes ---------------------------------------------------------------
notes = (
    "NOTES\n"
    "1. Servo power comes ONLY from the bench PSU into the green V+ terminal. Leave the header V+ pin empty; never join it to the Nano 5V.\n"
    "2. Grounds are shared: Nano GND ↔ PCA9685 GND; the PCA9685 links its logic GND and V+ GND on the board.\n"
    "3. Servo plug orientation on each 3-pin header: brown/black = GND, red = V+, orange/yellow = PWM signal.\n"
    "4. Check polarity and V+/GND for shorts with a multimeter before switching on. Label every servo lead with its channel.\n"
    "5. Turn PSU OUTPUT off while uploading firmware or rewiring. Do not run the unmodified starter code on the arm."
)
ax.text(3, 2, notes, fontsize=9.5, va="bottom", ha="left", family="monospace",
        bbox=dict(boxstyle="round,pad=0.6", fc="#f4f4f4", ec=GREY))

# Legend
legend = [(RED, "+5 V servo power"), (BLACK, "GND"), (ORANGE, "5 V logic"),
          (BLUE, "I2C SDA"), (GREEN, "I2C SCL"), (PURPLE, "servo lead (3-wire)"),
          (GREY, "USB")]
for i, (c, t) in enumerate(legend):
    y = 33 - i * 2.6
    ax.plot([3, 7], [y, y], color=c, lw=3)
    ax.text(8, y, t, va="center", fontsize=9)

fig.savefig(OUT, dpi=150, bbox_inches="tight", facecolor="white")
print(f"wrote {OUT}")
