#!/usr/bin/env python3
"""
Camera calibration: lay an A4 sheet on the table, click its four corners.

    python3 calibrate.py                    # sheet centred 180 mm in front of the base
    python3 calibrate.py --centre-x 170     # if you placed it somewhere else

Click the corners in this order (as seen from the arm's base):
    1 far-left   2 far-right   3 near-right   4 near-left
Saves calibration.json for sorter.py.
"""
import argparse

import cv2

from armsorter import calibration as cal


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--centre-x", type=float, default=180.0, help="sheet centre, mm in front of the base")
    ap.add_argument("--centre-y", type=float, default=0.0, help="sheet centre, mm to the left (+) / right (-)")
    ap.add_argument("--out", default="calibration.json")
    args = ap.parse_args()

    cam = cv2.VideoCapture(args.camera)
    clicks = []
    names = ["far-left", "far-right", "near-right", "near-left"]

    def on_click(event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN and len(clicks) < 4:
            clicks.append((x, y))
            print(f"corner {len(clicks)} ({names[len(clicks) - 1]}): pixel {x}, {y}")

    cv2.namedWindow("calibrate")
    cv2.setMouseCallback("calibrate", on_click)
    while len(clicks) < 4:
        ok, frame = cam.read()
        if not ok:
            raise RuntimeError("camera frame not available")
        for p in clicks:
            cv2.circle(frame, p, 6, (0, 0, 255), -1)
        hint = f"click corner {len(clicks) + 1}: {names[len(clicks)]}"
        cv2.putText(frame, hint, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.imshow("calibrate", frame)
        if cv2.waitKey(20) & 0xFF == 27:
            return
    h = cal.homography(clicks, cal.a4_corners(args.centre_x, args.centre_y))
    cal.save(h, args.out)
    print("saved", args.out)
    cam.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
