#!/usr/bin/env python3
"""
Simulation: watch the arm sort a table of objects, no hardware needed.

Uses the real planner, inverse kinematics and servo limits. Objects come from a
pretend YOLO detector, so you can try new layouts or bins in config.py safely.

    python3 simulate.py                        # opens an animated window
    python3 simulate.py --gif sorting.gif      # saves an animated GIF instead
"""
import argparse

import matplotlib

from armsorter import config as C
from armsorter.kinematics import fk, from_servo
from armsorter.planner import choose_target, interpolate, plan_pick_and_place

SCENE = [  # what a YOLO detector would report: (label, confidence, x_mm, y_mm)
    ("cup", 0.91, 175, 45),
    ("apple", 0.88, 140, -35),
    ("sports ball", 0.83, 195, -10),
    ("bottle", 0.79, 120, 30),
    ("person", 0.95, 400, 0),        # ignored: no bin for people (and out of reach)
]
COLOURS = {"cup": "#2563eb", "bottle": "#2563eb", "apple": "#dc2626", "orange": "#f97316",
           "banana": "#eab308", "sports ball": "#16a34a", "scissors": "#16a34a", "cell phone": "#16a34a"}
BIN_COLOURS = {"A": "#2563eb", "B": "#dc2626", "C": "#16a34a"}
STEPS = 7          # animation frames per move


def build_frames():
    """List of (servo_angles, objects_on_table, held_object, caption)."""
    table = [list(o) for o in SCENE]
    sorted_into = {b: 0 for b in C.BINS}
    frames, pose, held = [], C.HOME, None
    for _ in range(len(SCENE)):
        target = choose_target([tuple(o) for o in table])
        if target is None:
            break
        caption = f"YOLO: {target.label} ({target.confidence:.0%})  ->  bin {target.bin}"
        for step, nxt in plan_pick_and_place(target):
            if step == "grab":
                table = [o for o in table if not (o[0] == target.label and o[2] == target.x and o[3] == target.y)]
                held = target.label
            for a in interpolate(pose, nxt, STEPS):
                frames.append((a, [tuple(o) for o in table], held, f"{caption}   [{step}]"))
            if step == "release":
                sorted_into[target.bin] += 1
                held = None
            pose = nxt
    frames += [(pose, [tuple(o) for o in table], None, "Table clear - person ignored (no bin)")] * 12
    return frames


def animate(gif=None, preview=None):
    if gif:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    frames = build_frames()
    fig = plt.figure(figsize=(6.0, 4.6), dpi=90)
    ax = fig.add_subplot(111, projection="3d")
    fig.subplots_adjust(left=-0.1, right=1.1, bottom=-0.02, top=1.1)

    title = fig.text(0.5, 0.95, "", ha="center", fontsize=10, weight="bold", color="#111827")

    def draw(i):
        angles, table, held, caption = frames[i]
        ax.cla()
        ax.set_xlim(-60, 240); ax.set_ylim(-180, 180); ax.set_zlim(0, 240)
        ax.set_box_aspect((300, 360, 240), zoom=1.0)
        ax.view_init(elev=24, azim=-58 + 0.15 * i)
        ax.set_axis_off()
        # table and bins
        ax.plot([-60, 240, 240, -60, -60], [-180, -180, 180, 180, -180], [0] * 5, color="#9ca3af", lw=1)
        for b, (bx, by) in C.BINS.items():
            s = 24
            ax.plot([bx - s, bx + s, bx + s, bx - s, bx - s], [by - s, by - s, by + s, by + s, by - s], [0] * 5,
                    color=BIN_COLOURS[b], lw=2)
            ax.text(bx, by, 40, f"bin {b}", color=BIN_COLOURS[b], ha="center", fontsize=8, weight="bold")
        for label, conf, x, y in table:
            if label in COLOURS:
                ax.scatter([x], [y], [10], s=160, color=COLOURS[label], depthshade=False)
                ax.text(x, y, 26, label, fontsize=7, ha="center")
        # arm
        _, pts = fk(from_servo(angles))
        xs, ys, zs = zip(*pts)
        ax.plot([0, 0], [0, 0], [0, C.SHOULDER_Z], color="#374151", lw=10, solid_capstyle="butt")   # base column
        ax.plot([0, xs[1]], [0, ys[1]], [C.SHOULDER_Z] * 2, color="#374151", lw=6)                  # shoulder bracket
        ax.plot(xs[1:4], ys[1:4], zs[1:4], color="#f97316", lw=7, solid_capstyle="round")         # upper arm + forearm
        ax.plot(xs[3:5], ys[3:5], zs[3:5], color="#374151", lw=4)                               # gripper
        ax.scatter(xs[1:4], ys[1:4], zs[1:4], s=55, color="#111827", depthshade=False)          # joints
        gap = 4 + 14 * (C.GRIP_CLOSED - angles[4]) / (C.GRIP_CLOSED - C.GRIP_OPEN)
        tx, ty, tz = pts[-1]
        for d in (-gap, gap):
            ax.plot([tx + d * 0.0, tx], [ty + d, ty + d], [tz, tz + 22], color="#374151", lw=2.5)
        if held:
            ax.scatter([tx], [ty], [tz - 6], s=160, color=COLOURS[held], depthshade=False)
        title.set_text(caption)

    if preview is not None:
        draw(preview); fig.savefig(gif or "preview.png"); return
    anim = FuncAnimation(fig, draw, frames=len(frames), interval=60)
    if gif:
        anim.save(gif, writer=PillowWriter(fps=16))
        print(f"saved {gif} ({len(frames)} frames)")
    else:
        plt.show()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--gif", help="save an animated GIF instead of opening a window")
    animate(ap.parse_args().gif)
