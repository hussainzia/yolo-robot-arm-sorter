"""
Single source of truth for the arm: geometry, servo limits, bins and the YOLO
class -> bin mapping. The CAD script (cad/cad-source/arm_cad.py) reads the same
numbers, so the kinematics always match the 3D model.

Frame: origin at the centre of the base on the table, +X forward, +Y left, +Z up, mm.
"""

# ---------------- geometry (mm) ----------------
SHOULDER_Z = 90.5     # height of the shoulder axis above the table
L1 = 120.0            # shoulder axis -> elbow axis (upper arm)
L2 = 120.0            # elbow axis -> wrist axis (forearm)
TOOL = 75.0           # wrist axis -> fingertips (gripper points straight down when picking)
LATERAL = 28.5        # sideways offset of the arm plane from the base axis (+Y), set by the servo stack

# ---------------- servos ----------------
# Order on the wire: base, shoulder, elbow, wrist, gripper
SERVO_NAMES = ("base", "shoulder", "elbow", "wrist", "gripper")
SERVO_MIN = (0, 15, 0, 0, 20)
SERVO_MAX = (180, 165, 160, 180, 110)
HOME = (90, 120, 120, 90, 30)          # folded up, out of the camera's view
GRIP_OPEN = 30
GRIP_CLOSED = 100

# ---------------- pick and place ----------------
HOVER = 60.0          # mm above an object / bin before descending
TABLE_Z = 0.0
PICK_Z = 15.0         # fingertip height when grabbing (half the height of a typical small object)
DROP_Z = 70.0         # fingertip height when releasing over a bin

# Bins in table coordinates (x, y), reachable on the left and right of the base.
BINS = {
    "A": (80.0, 125.0),
    "B": (-15.0, 140.0),
    "C": (60.0, -140.0),
}

# YOLO (COCO) class -> bin. Anything not listed is ignored.
CLASS_TO_BIN = {
    "bottle": "A",
    "cup": "A",
    "apple": "B",
    "orange": "B",
    "banana": "B",
    "sports ball": "C",
    "scissors": "C",
    "cell phone": "C",
}

CONFIDENCE = 0.5      # minimum YOLO confidence
