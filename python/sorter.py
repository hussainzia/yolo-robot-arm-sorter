#!/usr/bin/env python3
"""
YOLO Robot Arm Sorter - main program.

The camera finds objects with YOLO, the planner picks the most confident one
the arm can reach, and the arm drops it into the bin for its class
(config.py: CLASS_TO_BIN). Repeats until the table is clear.

    python3 sorter.py --port COM5               # Windows
    python3 sorter.py --port /dev/ttyUSB0       # Linux / Raspberry Pi
    python3 sorter.py --dry-run                 # no arm: print the plan only

Run calibrate.py once first so pixels can be turned into millimetres.
"""
import argparse
import time

import cv2

from armsorter import calibration as cal
from armsorter import config as C
from armsorter.kinematics import Unreachable
from armsorter.planner import choose_target, plan_pick_and_place
from armsorter.vision import YoloDetector, to_table


def main():
    ap = argparse.ArgumentParser(description="YOLO robot arm sorter")
    ap.add_argument("--port", help="Arduino serial port (omit with --dry-run)")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--calib", default="calibration.json")
    ap.add_argument("--model", default="yolo11n.pt")
    ap.add_argument("--dry-run", action="store_true", help="plan only, do not move the arm")
    args = ap.parse_args()
    if not args.dry_run and not args.port:
        ap.error("give --port, or use --dry-run")

    h = cal.load(args.calib)
    detector = YoloDetector(args.model)
    cam = cv2.VideoCapture(args.camera)
    arm = None
    if not args.dry_run:
        from armsorter.serial_link import ArmLink
        arm = ArmLink(args.port)
        arm.home()

    print("Sorting. Press q in the camera window (or Ctrl+C) to stop.")
    try:
        while True:
            ok, frame = cam.read()
            if not ok:
                raise RuntimeError("camera frame not available")
            pixel_dets = detector.detect(frame)
            for label, conf, px, py in pixel_dets:
                cv2.circle(frame, (int(px), int(py)), 6, (0, 255, 0), 2)
                cv2.putText(frame, f"{label} {conf:.2f}", (int(px) + 8, int(py)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.imshow("YOLO arm sorter", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break

            target = choose_target(to_table(pixel_dets, h))
            if target is None:
                time.sleep(0.3)
                continue
            print(f"-> {target.label} ({target.confidence:.2f}) at x={target.x:.0f} y={target.y:.0f} mm -> bin {target.bin}")
            try:
                plan = plan_pick_and_place(target)
            except Unreachable as e:
                print("   skipped:", e)
                continue
            for step, angles in plan:
                print(f"   {step:14s} {angles}")
                if arm:
                    arm.move(angles)
            if args.dry_run:
                time.sleep(2)          # nothing moves, so wait before planning again
    except KeyboardInterrupt:
        pass
    finally:
        if arm:
            arm.home()
            arm.close()
        cam.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
