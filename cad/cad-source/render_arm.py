#!/usr/bin/env python3
"""Shaded preview images of the arm (matplotlib, no CAD GUI needed):  python3 render_arm.py"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                     # noqa: E402
import numpy as np                                                  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection             # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import arm_cad as A                                                 # noqa: E402
from armsorter import config as C                                   # noqa: E402
from armsorter.kinematics import ik, to_servo                       # noqa: E402

LIGHT = np.array([0.35, -0.5, 0.8]) / np.linalg.norm([0.35, -0.5, 0.8])


def triangles(parts):
    tris, cols = [], []
    for solid, col in parts.values():
        v, t = solid.val().tessellate(0.3, 0.3)
        V = np.array([[p.x, p.y, p.z] for p in v])
        P = V[np.array(t)]
        n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
        shade = 0.45 + 0.55 * np.abs(n @ LIGHT)
        tris.append(P)
        cols.append(np.clip(np.array(A.COL[col])[None, :] * shade[:, None], 0, 1))
    return np.concatenate(tris), np.concatenate(cols)


def draw(ax, angles, elev, azim, title, bins=False):
    P, Cc = triangles(A.build(angles))
    ax.add_collection3d(Poly3DCollection(P, facecolors=Cc, edgecolors="none"))
    if bins:
        for name, (bx, by) in C.BINS.items():
            s = 24
            ax.plot([bx - s, bx + s, bx + s, bx - s, bx - s], [by - s, by - s, by + s, by + s, by - s], [0] * 5,
                    color="#2563eb", lw=1.5)
            ax.text(bx, by, 4, name, color="#2563eb", fontsize=9, ha="center")
    ax.set_xlim(-110, 230); ax.set_ylim(-170, 170); ax.set_zlim(0, 300)
    ax.set_box_aspect((340, 340, 300), zoom=1.45)
    ax.view_init(elev, azim)
    ax.set_axis_off()
    ax.set_title(title, fontsize=11)


def main():
    out = os.path.join(HERE, "..", "..", "docs")
    pick = to_servo(ik(170, 20, C.PICK_Z), C.GRIP_CLOSED)
    fig = plt.figure(figsize=(12, 6), dpi=110)
    draw(fig.add_subplot(121, projection="3d"), (90, 110, 110, 70, C.GRIP_OPEN), 20, -60, "Ready pose")
    draw(fig.add_subplot(122, projection="3d"), pick, 25, -35, "Grabbing an object (x=170, y=20 mm)", bins=True)
    fig.subplots_adjust(left=0, right=1, bottom=0, top=0.95, wspace=0)
    fig.savefig(os.path.join(out, "arm_cad_render.png"), facecolor="white", bbox_inches="tight", pad_inches=0.05)
    from PIL import Image, ImageChops                               # trim the white margin
    path = os.path.join(out, "arm_cad_render.png")
    im = Image.open(path).convert("RGB")
    bbox = ImageChops.difference(im, Image.new("RGB", im.size, "white")).getbbox()
    im.crop((max(bbox[0] - 20, 0), max(bbox[1] - 20, 0), min(bbox[2] + 20, im.width), min(bbox[3] + 20, im.height))).save(path)
    print("saved docs/arm_cad_render.png")


if __name__ == "__main__":
    main()
