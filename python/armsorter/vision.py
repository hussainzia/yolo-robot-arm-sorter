"""
YOLO object detection (Ultralytics) and conversion to table coordinates.

The camera looks down at the table from above (straight down or at an angle;
the homography from calibrate.py corrects the perspective).
"""
from . import calibration as cal
from . import config as C


class YoloDetector:
    def __init__(self, model="yolo11n.pt"):
        from ultralytics import YOLO          # pip install ultralytics  (AGPL-3.0, see README)
        self.model = YOLO(model)

    def detect(self, frame_bgr):
        """List of (label, confidence, x_pixel, y_pixel) for every object found."""
        result = self.model.predict(frame_bgr, conf=C.CONFIDENCE * 0.8, verbose=False)[0]
        out = []
        for box in result.boxes:
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
            out.append((result.names[int(box.cls)], float(box.conf), (x1 + x2) / 2, (y1 + y2) / 2))
        return out


def to_table(detections, h):
    """Pixel detections -> (label, confidence, x_mm, y_mm) using the calibration homography."""
    return [(label, conf, *cal.apply(h, px, py)) for label, conf, px, py in detections]
