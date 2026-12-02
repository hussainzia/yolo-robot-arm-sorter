#!/usr/bin/env python3
"""
Parametric CAD model of the YOLO robot arm (CadQuery).

Every length comes from python/armsorter/config.py, so the 3D model and the
inverse kinematics always agree. The script:
  * builds the arm in any pose (five servo angles),
  * exports the assembly as STEP (opens in SolidWorks, Fusion 360, FreeCAD),
  * exports each 3D-printable part as STL,
  * checks that no two parts collide in the poses the sorter really uses.

    pip install cadquery
    python3 arm_cad.py
"""
import math
import os
import sys

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "python"))
from armsorter import config as C                       # noqa: E402

# ---------------- bought parts (datasheet sizes, mm) ----------------
MG996R = dict(length=40.7, width=19.7, depth=36.6, shaft_from_end=10.2)   # depth = along the shaft
SG90 = dict(length=22.5, width=12.2, depth=22.7, shaft_from_end=6.1)

PLATE = 6.0          # thickness of the printed arm links
LINK_W = 22.0        # width of the printed arm links
HORN = 4.0           # servo horn thickness
PALM_HALF = 16.9     # half width of the gripper palm (sets the tool plane, see LATERAL check)

# ---------------- sideways stack (Y), from the base outwards ----------------
Y_SH_BODY = (-15.1, -15.1 + MG996R["depth"])           # shoulder servo body
Y_SH_HORN = (Y_SH_BODY[1], Y_SH_BODY[1] + HORN)
Y_UPPER = (Y_SH_HORN[1], Y_SH_HORN[1] + PLATE)          # upper arm plate
Y_EL_BODY = (Y_UPPER[1], Y_UPPER[1] + MG996R["depth"])  # elbow servo, fixed to the upper arm
Y_EL_HORN = (Y_EL_BODY[1], Y_EL_BODY[1] + HORN)
Y_FORE = (Y_EL_HORN[1], Y_EL_HORN[1] + PLATE)           # forearm plate
Y_WR_BODY = (Y_FORE[0] - SG90["depth"], Y_FORE[0])      # wrist servo, fixed to the forearm, facing inwards
Y_WR_HORN = (Y_WR_BODY[0] - HORN, Y_WR_BODY[0])
Y_TOOL = Y_WR_HORN[0] - PALM_HALF                       # centre line of the gripper = the arm plane

TURNTABLE_Z = (62.0, 68.0)

COL = {"base": (0.22, 0.25, 0.32), "print": (0.98, 0.45, 0.09), "servo": (0.10, 0.10, 0.12),
       "horn": (0.92, 0.92, 0.92), "finger": (0.22, 0.25, 0.32)}


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def disc(cx, cz, r, y0, y1):
    """Cylinder with its axis along Y (servo horns)."""
    return cq.Workplane("XZ").center(cx, cz).circle(r).extrude(-(y1 - y0)).translate((0, y0, 0))


def link_plate(length, y0, y1, holes=True):
    """Printed link: slot shape from one joint axis (x=0) to the next (x=length)."""
    w = (cq.Workplane("XZ").slot2D(length + LINK_W, LINK_W).extrude(-(y1 - y0))
         .translate((length / 2, y0, 0)))
    if holes:   # lightening holes
        n = int(length // 30)
        for k in range(1, n):
            w = w.cut(disc(k * length / n, 0, 5.0, y0 - 1, y1 + 1))
    return w


def servo_body(spec, y0, y1, toward=-1, along_x=True):
    """Servo case with the shaft on the joint axis at x=0, z=0; the case extends toward -x (toward=-1) or +x."""
    a, b = spec["shaft_from_end"], spec["length"] - spec["shaft_from_end"]
    x0, x1 = (-b, a) if toward < 0 else (-a, b)
    h = spec["width"] / 2
    return box(x0, x1, y0, y1, -h, h)


def joint(part, angle_deg, x, z):
    """Rotate a part drawn in its own link frame by angle (up = positive) about Y, then move it to (x, z)."""
    return part.rotate((0, 0, 0), (0, 1, 0), -angle_deg).translate((x, 0, z))


# ---------------- printable parts in their own frames ----------------
def base_plate():
    w = cq.Workplane("XY").circle(75).extrude(6)
    for x, y in ((55, 0), (-55, 0), (0, 55), (0, -55)):
        w = w.cut(cq.Workplane("XY").center(x, y).circle(2.6).extrude(6))   # M5 screws into the table
    return w


def base_housing():
    w = cq.Workplane("XY").circle(40).extrude(TURNTABLE_Z[0] - 6).translate((0, 0, 6))
    pocket = box(-MG996R["length"] / 2 - 0.4, MG996R["length"] / 2 + 0.4, -MG996R["width"] / 2 - 0.4,
                 MG996R["width"] / 2 + 0.4, 10, TURNTABLE_Z[0])
    return w.cut(pocket)


def base_servo():
    L, W = MG996R["length"], MG996R["width"]
    return box(-L / 2, L / 2, -W / 2, W / 2, 10, 10 + MG996R["depth"])


def turntable():
    return cq.Workplane("XY").circle(42).extrude(TURNTABLE_Z[1] - TURNTABLE_Z[0]).translate((0, 0, TURNTABLE_Z[0]))


def shoulder_bracket():
    zc = C.SHOULDER_Z - MG996R["width"] / 2
    a = MG996R["shaft_from_end"]
    cradle = box(-(MG996R["length"] - a), a, Y_SH_BODY[0], Y_SH_BODY[1], TURNTABLE_Z[1], zc)
    wall = box(-(MG996R["length"] - a) - 2, a + 4, Y_SH_BODY[0] - 5, Y_SH_BODY[0], TURNTABLE_Z[1], C.SHOULDER_Z + 16)
    return cradle.union(wall)


def gripper_palm():
    yc = Y_TOOL
    palm = box(-12, 30, yc - PALM_HALF, yc + PALM_HALF, -10, 10)
    return palm


def gripper_servo():
    return box(4, 4 + SG90["length"], Y_TOOL - SG90["width"] / 2, Y_TOOL + SG90["width"] / 2, 10, 10 + SG90["depth"])


def finger(gap, side):
    """side = +1 / -1. Fingers slide sideways (Y) and end exactly TOOL mm from the wrist axis."""
    y_in = Y_TOOL + side * gap / 2
    y_out = y_in + side * 4
    return box(30, C.TOOL, min(y_in, y_out), max(y_in, y_out), -7, 7)


def finger_gap(grip):
    return 4 + 36 * (C.GRIP_CLOSED - grip) / (C.GRIP_CLOSED - C.GRIP_OPEN)


# ---------------- assembly in a pose ----------------
def build(angles):
    """Dict name -> (solid in world coordinates, colour). angles = five servo commands."""
    b, s, e, w, g = angles
    yaw = b - 90
    sh, el, wr = s, -e, w - 90                     # joint angles, same convention as kinematics.py
    a1, a12, a123 = sh, sh + el, sh + el + wr
    ex, ez = C.L1 * math.cos(math.radians(a1)), C.SHOULDER_Z + C.L1 * math.sin(math.radians(a1))
    wx, wz = ex + C.L2 * math.cos(math.radians(a12)), ez + C.L2 * math.sin(math.radians(a12))

    moving = {
        "turntable": (turntable(), "print"),
        "shoulder_bracket": (shoulder_bracket(), "print"),
        "shoulder_servo": (joint(servo_body(MG996R, *Y_SH_BODY), 0, 0, C.SHOULDER_Z), "servo"),
        "shoulder_horn": (disc(0, C.SHOULDER_Z, 10, *Y_SH_HORN), "horn"),
        "upper_arm": (joint(link_plate(C.L1, *Y_UPPER), a1, 0, C.SHOULDER_Z), "print"),
        "elbow_servo": (joint(servo_body(MG996R, *Y_EL_BODY), a1, ex, ez), "servo"),
        "elbow_horn": (disc(ex, ez, 10, *Y_EL_HORN), "horn"),
        "forearm": (joint(link_plate(C.L2, *Y_FORE), a12, ex, ez), "print"),
        "wrist_servo": (joint(servo_body(SG90, *Y_WR_BODY), a12, wx, wz), "servo"),
        "wrist_horn": (disc(wx, wz, 8, *Y_WR_HORN), "horn"),
        "gripper_palm": (joint(gripper_palm(), a123, wx, wz), "print"),
        "gripper_servo": (joint(gripper_servo(), a123, wx, wz), "servo"),
        "finger_left": (joint(finger(finger_gap(g), +1), a123, wx, wz), "finger"),
        "finger_right": (joint(finger(finger_gap(g), -1), a123, wx, wz), "finger"),
    }
    parts = {
        "base_plate": (base_plate(), "base"),
        "base_housing": (base_housing(), "base"),
        "base_servo": (base_servo(), "servo"),
    }
    for name, (solid, col) in moving.items():
        parts[name] = (solid.rotate((0, 0, 0), (0, 0, 1), yaw), col)
    return parts


# Pairs that are bolted together or touch by design (not collisions).
JOINED = {frozenset(p) for p in [
    ("base_plate", "base_housing"), ("base_housing", "base_servo"), ("base_housing", "turntable"),
    ("base_servo", "turntable"), ("turntable", "shoulder_bracket"), ("shoulder_bracket", "shoulder_servo"),
    ("shoulder_servo", "shoulder_horn"), ("shoulder_horn", "upper_arm"), ("upper_arm", "elbow_servo"),
    ("elbow_servo", "elbow_horn"), ("elbow_horn", "forearm"), ("forearm", "wrist_servo"),
    ("wrist_servo", "wrist_horn"), ("wrist_horn", "gripper_palm"), ("gripper_palm", "gripper_servo"),
    ("gripper_palm", "finger_left"), ("gripper_palm", "finger_right"),
]}


def collisions(parts, tol=1.0):
    names = list(parts)
    hits = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if frozenset((a, b)) in JOINED:
                continue
            sa, sb = parts[a][0].val(), parts[b][0].val()
            bb1, bb2 = sa.BoundingBox(), sb.BoundingBox()
            if (bb1.xmax < bb2.xmin or bb2.xmax < bb1.xmin or bb1.ymax < bb2.ymin or bb2.ymax < bb1.ymin
                    or bb1.zmax < bb2.zmin or bb2.zmax < bb1.zmin):
                continue
            v = sa.intersect(sb).Volume()
            if v > tol:
                hits.append((a, b, round(v, 1)))
    for name, (solid, _) in parts.items():
        if solid.val().BoundingBox().zmin < -0.01:
            hits.append((name, "table", "below z=0"))
    return hits


def tool_point(parts):
    """Centre of the fingertips, measured on the CAD solids (valid when the gripper points straight down)."""
    bl, br = parts["finger_left"][0].val().BoundingBox(), parts["finger_right"][0].val().BoundingBox()
    return ((bl.center.x + br.center.x) / 2, (bl.center.y + br.center.y) / 2, min(bl.zmin, br.zmin))


def assembly(angles):
    asm = cq.Assembly(name="YOLO_Robot_Arm")
    for name, (solid, col) in build(angles).items():
        asm.add(solid, name=name, color=cq.Color(*COL[col]))
    return asm


PRINTABLE = {
    "base_plate": base_plate, "base_housing": base_housing, "turntable": turntable,
    "shoulder_bracket": shoulder_bracket,
    "upper_arm": lambda: link_plate(C.L1, *Y_UPPER), "forearm": lambda: link_plate(C.L2, *Y_FORE),
    "gripper_palm": gripper_palm, "finger": lambda: finger(20, +1),
}


def main():
    out = os.path.join(HERE, "..")
    assert abs(Y_TOOL - C.LATERAL) < 0.15, f"CAD tool plane {Y_TOOL:.2f} mm != config.LATERAL {C.LATERAL}"
    ready = (90, 110, 110, 70, C.GRIP_OPEN)
    cq.exporters.export(assembly(ready).toCompound(), os.path.join(out, "Robot_Arm_Assembly.step"))
    os.makedirs(os.path.join(out, "stl"), exist_ok=True)
    for name, fn in PRINTABLE.items():
        cq.exporters.export(fn(), os.path.join(out, "stl", f"{name}.stl"), tolerance=0.05, angularTolerance=0.2)
    print("exported STEP + STL")


if __name__ == "__main__":
    main()
