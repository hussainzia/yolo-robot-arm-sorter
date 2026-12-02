"""
Camera pixel -> table position (mm) with a homography.

Calibrate once: put an A4 sheet (297 x 210 mm) on the table at a known position,
click its four corners in the camera image (calibrate.py), and the 3x3 matrix
is saved to calibration.json. Works with any camera angle, as long as the
objects are flat on the table.
"""
import json

import numpy as np


def homography(src, dst):
    """3x3 matrix H mapping four (or more) src points to dst points (DLT, least squares)."""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    if len(src) < 4 or len(src) != len(dst):
        raise ValueError("need at least 4 point pairs")
    rows = []
    for (x, y), (u, v) in zip(src, dst):
        rows.append([-x, -y, -1, 0, 0, 0, u * x, u * y, u])
        rows.append([0, 0, 0, -x, -y, -1, v * x, v * y, v])
    _, _, vt = np.linalg.svd(np.asarray(rows))
    h = vt[-1].reshape(3, 3)
    return h / h[2, 2]


def apply(h, x, y):
    p = h @ np.array([x, y, 1.0])
    return float(p[0] / p[2]), float(p[1] / p[2])


def a4_corners(centre_x=180.0, centre_y=0.0):
    """Table coordinates of an A4 sheet (landscape across the X axis) centred in front of the arm.
    Order: far-left, far-right, near-right, near-left (as seen from the camera above the table)."""
    hx, hy = 210 / 2, 297 / 2
    return [(centre_x + hx, centre_y + hy), (centre_x + hx, centre_y - hy),
            (centre_x - hx, centre_y - hy), (centre_x - hx, centre_y + hy)]


def save(h, path="calibration.json"):
    with open(path, "w") as f:
        json.dump({"homography": np.asarray(h).tolist()}, f, indent=2)


def load(path="calibration.json"):
    with open(path) as f:
        return np.array(json.load(f)["homography"])
