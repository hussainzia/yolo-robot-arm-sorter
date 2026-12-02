"""
Forward and inverse kinematics for the 4-DOF arm (+ gripper).

Joint angles (degrees):
  yaw      base rotation about Z, 0 = arm pointing along +X
  shoulder angle of the upper arm above horizontal
  elbow    angle of the forearm relative to the upper arm (0 = straight, negative = bent down)
  wrist    angle of the gripper relative to the forearm
The arm plane is offset sideways by LATERAL from the base axis, so the base yaw
is corrected for that offset in ik().
"""
import math
from dataclasses import dataclass

from . import config as C


class Unreachable(ValueError):
    pass


@dataclass
class Joints:
    yaw: float
    shoulder: float
    elbow: float
    wrist: float


def fk(j: Joints):
    """Fingertip position (x, y, z) and the joint positions for drawing."""
    t1 = math.radians(j.shoulder)
    t12 = t1 + math.radians(j.elbow)
    t123 = t12 + math.radians(j.wrist)
    # positions in the arm plane: r = distance from the base axis along the arm, h = height
    pts = [(0.0, 0.0), (0.0, C.SHOULDER_Z)]
    r, h = 0.0, C.SHOULDER_Z
    r, h = r + C.L1 * math.cos(t1), h + C.L1 * math.sin(t1); pts.append((r, h))       # elbow
    r, h = r + C.L2 * math.cos(t12), h + C.L2 * math.sin(t12); pts.append((r, h))     # wrist
    r, h = r + C.TOOL * math.cos(t123), h + C.TOOL * math.sin(t123); pts.append((r, h))  # fingertip
    yaw = math.radians(j.yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    world = [(rr * c - C.LATERAL * s, rr * s + C.LATERAL * c, hh) for rr, hh in pts]
    world[0] = (0.0, 0.0, 0.0)                       # base centre on the table
    world[1] = (-C.LATERAL * s, C.LATERAL * c, C.SHOULDER_Z)
    return world[-1], world


def ik(x, y, z):
    """Joint angles that put the fingertip at (x, y, z) with the gripper pointing straight down."""
    rho2 = x * x + y * y
    if rho2 <= C.LATERAL ** 2:
        raise Unreachable("target is inside the base")
    r = math.sqrt(rho2 - C.LATERAL ** 2)              # reach along the arm direction
    yaw = math.degrees(math.atan2(y, x) - math.atan2(C.LATERAL, r))

    wr, wh = r, z + C.TOOL - C.SHOULDER_Z             # wrist point (tool hangs straight down)
    d2 = wr * wr + wh * wh
    c2 = (d2 - C.L1 ** 2 - C.L2 ** 2) / (2 * C.L1 * C.L2)
    if not -1.0 <= c2 <= 1.0:
        raise Unreachable(f"({x:.0f}, {y:.0f}, {z:.0f}) is out of reach")
    elbow = -math.degrees(math.acos(c2))              # elbow-up solution
    e = math.radians(elbow)
    shoulder = math.degrees(math.atan2(wh, wr) - math.atan2(C.L2 * math.sin(e), C.L1 + C.L2 * math.cos(e)))
    wrist = -90.0 - shoulder - elbow                  # keep the gripper vertical
    return Joints(yaw, shoulder, elbow, wrist)


def to_servo(j: Joints, grip):
    """Joint angles -> the five servo commands (degrees, 0..180), checked against the limits."""
    raw = (90 + j.yaw, j.shoulder, -j.elbow, 90 + j.wrist, grip)
    out = []
    for name, v, lo, hi in zip(C.SERVO_NAMES, raw, C.SERVO_MIN, C.SERVO_MAX):
        if not lo - 0.5 <= v <= hi + 0.5:
            raise Unreachable(f"{name} servo would need {v:.0f} deg (limit {lo}-{hi})")
        out.append(int(round(min(max(v, lo), hi))))
    return tuple(out)


def from_servo(angles):
    """Servo commands -> joint angles (inverse of to_servo, for simulation and tests)."""
    b, s, e, w, _ = angles
    return Joints(b - 90, s, -e, w - 90)


def reachable(x, y, z=C.PICK_Z):
    try:
        to_servo(ik(x, y, z), C.GRIP_OPEN)
        to_servo(ik(x, y, z + C.HOVER), C.GRIP_OPEN)
        return True
    except Unreachable:
        return False
