# Third-party notices

This repository contains only original code. These libraries are installed separately (`pip install -r python/requirements.txt`) and are not copied into the repository:

| Library | License | Used for |
|---|---|---|
| [Ultralytics](https://github.com/ultralytics/ultralytics) (YOLO11n model) | AGPL-3.0 | object detection in `python/armsorter/vision.py` |
| [OpenCV](https://opencv.org/) (`opencv-python`) | Apache-2.0 | camera capture and display |
| [NumPy](https://numpy.org/) | BSD-3-Clause | calibration maths |
| [Matplotlib](https://matplotlib.org/) | Matplotlib (PSF-style) | simulation and renders |
| [pySerial](https://github.com/pyserial/pyserial) | BSD-3-Clause | USB link to the Arduino |
| [CadQuery](https://github.com/CadQuery/cadquery) | Apache-2.0 | CAD script (optional) |
| Arduino `Servo` library | LGPL-2.1 | firmware |

**About YOLO and AGPL-3.0:** using Ultralytics for personal, study or open-source projects is fine. If you distribute a product built on it, or offer it as a network service, the AGPL requires you to release your complete source under the AGPL, unless you buy an Ultralytics Enterprise License. The kinematics, planner, firmware and CAD here do not depend on YOLO, so you can replace `vision.py` with any other detector.

The servo sizes used in the CAD model (MG996R, SG90) are taken from the public datasheet dimensions. The servos are modelled as simple boxes, not copied from vendor CAD files.
