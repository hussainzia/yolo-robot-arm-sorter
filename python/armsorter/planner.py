"""
Turns detections into a pick-and-place plan: a list of servo poses for one object.
"""
from dataclasses import dataclass

from . import config as C
from .kinematics import Unreachable, ik, reachable, to_servo


@dataclass
class Target:
    label: str
    confidence: float
    x: float          # table position of the object's centre (mm)
    y: float
    bin: str


def choose_target(detections):
    """Pick the most confident detection that has a bin and is within reach.
    detections: list of (label, confidence, x_mm, y_mm)."""
    candidates = [
        Target(label, conf, x, y, C.CLASS_TO_BIN[label])
        for label, conf, x, y in detections
        if label in C.CLASS_TO_BIN and conf >= C.CONFIDENCE and reachable(x, y)
    ]
    return max(candidates, key=lambda t: t.confidence) if candidates else None


def pose(x, y, z, grip):
    return to_servo(ik(x, y, z), grip)


def plan_pick_and_place(t: Target):
    """Servo poses: approach, descend, grab, lift, carry, lower, release, lift, home."""
    bx, by = C.BINS[t.bin]
    o, c = C.GRIP_OPEN, C.GRIP_CLOSED
    try:
        return [
            ("above object", pose(t.x, t.y, C.PICK_Z + C.HOVER, o)),
            ("descend", pose(t.x, t.y, C.PICK_Z, o)),
            ("grab", pose(t.x, t.y, C.PICK_Z, c)),
            ("lift", pose(t.x, t.y, C.PICK_Z + C.HOVER, c)),
            (f"over bin {t.bin}", pose(bx, by, C.DROP_Z + C.HOVER, c)),
            ("lower", pose(bx, by, C.DROP_Z, c)),
            ("release", pose(bx, by, C.DROP_Z, o)),
            ("clear", pose(bx, by, C.DROP_Z + C.HOVER, o)),
            ("home", C.HOME),
        ]
    except Unreachable as e:
        raise Unreachable(f"cannot plan {t.label}: {e}") from e


def interpolate(a, b, steps):
    """Joint-space straight line between two servo poses (used by the simulator)."""
    return [tuple(round(ai + (bi - ai) * k / steps, 2) for ai, bi in zip(a, b)) for k in range(1, steps + 1)]
