"""Core tests: kinematics, calibration, planning and the serial protocol.  Run:  python3 -m pytest tests"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from armsorter import calibration as cal                         # noqa: E402
from armsorter import config as C                                # noqa: E402
from armsorter.kinematics import Joints, Unreachable, fk, from_servo, ik, reachable, to_servo  # noqa: E402
from armsorter.planner import Target, choose_target, interpolate, plan_pick_and_place  # noqa: E402
from armsorter.serial_link import move_command                   # noqa: E402


@pytest.mark.parametrize("x,y,z", [(150, 0, 15), (200, 60, 15), (120, -90, 40), (180, 100, 75), (60, 140, 130), (60, -140, 70)])
def test_ik_then_fk_returns_to_the_target(x, y, z):
    j = ik(x, y, z)
    (px, py, pz), _ = fk(j)
    assert math.dist((px, py, pz), (x, y, z)) < 1e-6
    assert abs(j.shoulder + j.elbow + j.wrist + 90) < 1e-9          # gripper points straight down


def test_servo_round_trip_and_limits():
    j = ik(170, 30, 15)
    s = to_servo(j, C.GRIP_OPEN)
    back = from_servo(s)
    (px, py, pz), _ = fk(back)
    assert math.dist((px, py, pz), (170, 30, 15)) < 3.0             # servo rounding to 1 deg
    with pytest.raises(Unreachable):
        ik(500, 0, 15)                                               # too far
    with pytest.raises(Unreachable):
        ik(10, 5, 15)                                                # inside the base
    assert not reachable(-150, 0)                                    # behind the arm


def test_every_bin_and_the_main_pick_area_are_reachable():
    for x in range(100, 201, 20):                                # pick zone: 100-200 mm in front, +-60 mm sideways
        for y in range(-60, 61, 20):
            assert reachable(x, y), (x, y)
    for b, (x, y) in C.BINS.items():
        to_servo(ik(x, y, C.DROP_Z), C.GRIP_CLOSED)
        to_servo(ik(x, y, C.DROP_Z + C.HOVER), C.GRIP_CLOSED)


def test_homography_maps_the_a4_sheet_and_points_inside():
    pix = [(102, 88), (548, 95), (590, 410), (60, 400)]               # a tilted camera view
    table = cal.a4_corners()
    h = cal.homography(pix, table)
    for p, t in zip(pix, table):
        assert np.allclose(cal.apply(h, *p), t, atol=1e-6)
    hi = cal.homography(table, pix)                                  # centre of the sheet maps back
    cx, cy = cal.apply(hi, 180, 0)
    assert np.allclose(cal.apply(h, cx, cy), (180, 0), atol=1e-6)


def test_planner_picks_the_best_reachable_object():
    dets = [("person", 0.99, 150, 0), ("bottle", 0.40, 150, 0),      # not sortable / too unsure
            ("apple", 0.80, 400, 0),                                 # out of reach
            ("cup", 0.70, 160, 40), ("orange", 0.90, 180, -30)]
    t = choose_target(dets)
    assert (t.label, t.bin) == ("orange", "B")
    assert choose_target([("person", 0.9, 150, 0)]) is None


def test_plan_has_all_steps_and_grabs_before_lifting():
    plan = plan_pick_and_place(Target("cup", 0.9, 170, 20, "A"))
    names = [n for n, _ in plan]
    assert names[0] == "above object" and names[-1] == "home"
    grip = {n: p[4] for n, p in plan}
    assert grip["descend"] == C.GRIP_OPEN and grip["grab"] == C.GRIP_CLOSED and grip["release"] == C.GRIP_OPEN
    assert len(interpolate(plan[0][1], plan[1][1], 10)) == 10


def test_serial_command_format_and_checks():
    assert move_command((90, 100, 80, 45, 30)) == "M 90 100 80 45 30\n"
    with pytest.raises(ValueError):
        move_command((90, 100, 80, 45, 170))                         # gripper over its limit


def test_firmware_limits_match_python_config():
    import re
    here = os.path.dirname(os.path.abspath(__file__))
    src = open(os.path.join(here, "..", "..", "firmware", "arm_controller", "protocol.h")).read()

    def arr(name):
        return tuple(int(v) for v in re.search(name + r"\[N\] = \{([^}]*)\}", src).group(1).split(","))
    assert arr("MIN_DEG") == C.SERVO_MIN
    assert arr("MAX_DEG") == C.SERVO_MAX
    assert arr("HOME_DEG") == C.HOME


def test_vision_pixels_to_table_then_plan():
    from armsorter.vision import to_table
    pix = [(102, 88), (548, 95), (590, 410), (60, 400)]
    h = cal.homography(pix, cal.a4_corners())
    hi = cal.homography(cal.a4_corners(), pix)
    px, py = cal.apply(hi, 160, 20)                                  # where a cup at (160, 20) mm appears
    dets = to_table([("cup", 0.9, px, py)], h)
    assert dets[0][0] == "cup" and np.allclose(dets[0][2:], (160, 20), atol=1e-6)
    assert choose_target(dets).bin == "A"
