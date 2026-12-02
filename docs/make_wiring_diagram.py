#!/usr/bin/env python3
"""Draws docs/wiring_diagram.png.  python3 make_wiring_diagram.py"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                    # noqa: E402
from matplotlib.patches import FancyBboxPatch                      # noqa: E402

SIG, POS, NEG, USB = "#f97316", "#dc2626", "#111827", "#2563eb"

fig, ax = plt.subplots(figsize=(13, 8), dpi=120)
ax.set_xlim(-0.3, 13.2); ax.set_ylim(-2.6, 9.0); ax.axis("off")


def block(x, y, w, h, title, sub="", fc="#f3f4f6", ec="#374151"):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.12", fc=fc, ec=ec, lw=1.6))
    ax.text(x + w / 2, y + h - 0.32, title, ha="center", va="top", fontsize=11, weight="bold")
    if sub:
        ax.text(x + w / 2, y + h - 0.72, sub, ha="center", va="top", fontsize=8.5, color="#4b5563", linespacing=1.4)


def wire(xs, ys, c, lw=2.2):
    ax.plot(xs, ys, color=c, lw=lw, solid_capstyle="round", zorder=3)


def dot(x, y, c):
    ax.plot([x], [y], "o", color=c, ms=6, zorder=4)


# PC + camera
block(0, 6.7, 2.6, 1.4, "USB camera", "looks down at the table")
block(0, 3.2, 2.6, 2.6, "PC / laptop", "or Raspberry Pi 5\n\nsorter.py\nYOLO11n detection\nIK + planning")
wire([1.3, 1.3], [6.7, 5.8], USB, 3)
ax.text(1.4, 6.25, "USB", color=USB, fontsize=8.5)

# Arduino
block(3.8, 0.9, 3.0, 6.1, "Arduino Uno", "(or Nano)\narm_controller.ino", fc="#ecfeff", ec="#0e7490")
wire([2.6, 3.8], [4.5, 4.5], USB, 3)
ax.text(2.75, 4.62, "USB serial\n115200 baud", color=USB, fontsize=8.5, va="bottom")

servos = [("Base", "MG996R", 6.2, "D3"), ("Shoulder", "MG996R", 5.0, "D5"), ("Elbow", "MG996R", 3.8, "D6"),
          ("Wrist", "SG90", 2.6, "D9"), ("Gripper", "SG90", 1.4, "D10")]
GND_X, POS_X, SERVO_X = 8.3, 8.8, 10.0
for name, model, c, pin in servos:
    ys, yp, yn = c + 0.25, c, c - 0.25
    ax.text(6.7, ys, pin, ha="right", va="center", fontsize=9, weight="bold", color="#0e7490")
    block(SERVO_X, c - 0.5, 2.3, 1.0, "", fc="#fff7ed", ec="#c2410c")
    ax.text(SERVO_X + 1.25, c + 0.12, name, ha="center", va="center", fontsize=10.5, weight="bold")
    ax.text(SERVO_X + 1.25, c - 0.22, model, ha="center", va="center", fontsize=8.5, color="#4b5563")
    wire([6.8, SERVO_X], [ys, ys], SIG)
    wire([POS_X, SERVO_X], [yp, yp], POS); dot(POS_X, yp, POS)
    wire([GND_X, SERVO_X], [yn, yn], NEG); dot(GND_X, yn, NEG)
    for yy, cc in ((ys, SIG), (yp, POS), (yn, NEG)):
        ax.plot([SERVO_X], [yy], "s", color=cc, ms=5, zorder=5)

# power supply and rails
block(7.4, -1.75, 3.2, 1.15, "5-6 V power supply", "3 A or more (5 A recommended)", fc="#fef2f2", ec="#b91c1c")
wire([POS_X, POS_X], [-0.6, 6.2], POS, 2.8)
wire([GND_X, GND_X], [-0.6, 6.2 - 0.25], NEG, 2.8)
ax.text(POS_X + 0.08, -0.45, "+", color=POS, fontsize=13, weight="bold")
ax.text(GND_X - 0.3, -0.45, "−", color=NEG, fontsize=13, weight="bold")

# common ground
wire([5.3, 5.3, GND_X], [0.9, 0.2, 0.2], NEG)
dot(GND_X, 0.2, NEG)
ax.text(5.4, 0.95, "GND", fontsize=9, weight="bold", color="#0e7490", va="bottom")
ax.text(6.0, 0.28, "common ground", fontsize=8.5, color=NEG, va="bottom")

# capacitor note
ax.text(10.0, 7.2, "Put a 1000 µF capacitor across + and − near the servos.", fontsize=8.5, color="#4b5563")

# legend
for i, (c, label) in enumerate([(SIG, "signal"), (POS, "+5-6 V"), (NEG, "GND"), (USB, "USB")]):
    wire([0.1 + i * 1.55, 0.5 + i * 1.55], [-1.2, -1.2], c, 3)
    ax.text(0.6 + i * 1.55, -1.2, label, va="center", fontsize=9)

ax.text(0, 8.9, "YOLO Robot Arm Sorter - wiring", fontsize=15, weight="bold", va="top")
ax.text(0, -2.3, "Do not power the servos from the Arduino 5V pin: the MG996R stall current (~2.5 A each) would reset it.",
        fontsize=8.5, color="#b91c1c")

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "wiring_diagram.png")
fig.savefig(out, facecolor="white", bbox_inches="tight", pad_inches=0.15)
print("saved", out)
