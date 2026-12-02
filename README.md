# YOLO Robot Arm Sorter

A desktop robot arm that **sees objects with a camera, recognises them with YOLO and sorts them into bins**: cups and bottles go to bin A, fruit to bin B, and balls, phones and scissors to bin C.

![Simulation of the arm sorting four objects](docs/sorting_simulation.gif)

*The simulation above runs the real planner, inverse kinematics and servo limits. It shows the arm sorting a cup, an apple, a ball and a bottle, and ignoring a person because the config gives people no bin.*

| 3D model (CadQuery → STEP / STL) | Wiring |
|---|---|
| ![CAD render](docs/arm_cad_render.png) | ![Wiring diagram](docs/wiring_diagram.png) |

## How it works

```
USB camera ──► YOLO11n ──► pixel → mm (homography) ──► choose target ──► inverse kinematics ──► Arduino ──► 5 servos
 (PC / Pi)     "cup 0.91"     calibrate.py, A4 sheet     reachable + bin     5 servo angles      smooth moves
```

1. **Detect.** `vision.py` runs YOLO11n on each camera frame and returns the label, confidence and centre pixel of every object.
2. **Locate.** A homography, calibrated once by clicking the four corners of an A4 sheet, converts pixels into millimetres on the table. Because of this the camera can be mounted at an angle.
3. **Choose.** `planner.py` keeps the objects that have a bin (`CLASS_TO_BIN` in `config.py`), that are confident enough and that the arm can reach. It then takes the most confident one.
4. **Solve.** `kinematics.py` works out the base, shoulder, elbow and wrist angles that put the fingertips on the object with the gripper pointing straight down. It allows for the sideways offset of the arm plane and checks every servo limit.
5. **Move.** The plan is above → descend → grab → lift → over the bin → lower → release → home. Each pose is sent as `M b s e w g`, and the Arduino moves all five servos together with eased motion before replying `OK`.

## Hardware

| Part | Qty | Notes |
|---|---|---|
| MG996R servo | 3 | base, shoulder, elbow |
| SG90 servo | 2 | wrist, gripper |
| Arduino Uno or Nano | 1 | `firmware/arm_controller` |
| 5–6 V power supply, 3 A or more | 1 | powers the servos; **not** the Arduino 5V pin |
| 1000 µF capacitor | 1 | across the servo supply |
| USB webcam | 1 | mounted above the table, looking down |
| PC, laptop or Raspberry Pi 5 | 1 | runs YOLO and the planner |
| 3D-printed parts | 9 | `cad/stl/`: one of each, the finger twice; PLA, 30 % infill |

Arm geometry: shoulder 90.5 mm above the table, upper arm 120 mm, forearm 120 mm, tool 75 mm. The pick zone is 100–200 mm in front of the base and ±60 mm to the sides.

## Quick start

```bash
cd python
pip install -r requirements.txt

python3 simulate.py                      # watch it sort, no hardware needed
python3 -m pytest tests                  # 14 tests: IK/FK, calibration, planner, protocol

# with the real arm
python3 calibrate.py                     # once: click the A4 sheet's corners
python3 sorter.py --dry-run              # camera + YOLO, print the plan only
python3 sorter.py --port COM5            # Windows (Linux / Pi: /dev/ttyUSB0)
```

Firmware: open `firmware/arm_controller/arm_controller.ino` in the Arduino IDE and upload it. Its parser and motion code are also tested on a PC:

```bash
cd firmware/test
g++ -std=c++11 -Wall -I../arm_controller test_protocol.cpp -o test_protocol && ./test_protocol
```

CAD: `python3 cad/cad-source/arm_cad.py` rebuilds `Robot_Arm_Assembly.step` and the STL files. The STEP file opens in SolidWorks, Fusion 360 and FreeCAD. The script reads its dimensions from `python/armsorter/config.py`, so the model always matches the kinematics. The script also checks that the gripper lines up with the arm plane. A clash check for real sorter poses is in `arm_cad.collisions()`.

## Customising

Everything is in [`python/armsorter/config.py`](python/armsorter/config.py):

- `CLASS_TO_BIN`: which objects go where. Any of the 80 [COCO classes](https://docs.ultralytics.com/datasets/detect/coco/) works, and anything not listed is ignored.
- `BINS`: bin positions. The tests check that every bin can be reached.
- `L1`, `L2`, `TOOL`, `SHOULDER_Z`: link lengths if you build the arm bigger. Rerun the CAD script and the tests afterwards.
- `SERVO_MIN`, `SERVO_MAX` and `HOME` must match `firmware/arm_controller/protocol.h`, and a test fails if they don't.

## Project layout

```
python/
  armsorter/   config, kinematics, calibration, planner, vision (YOLO), serial_link
  sorter.py    main program          calibrate.py   camera calibration
  simulate.py  3D animation          tests/         pytest
firmware/
  arm_controller/   arm_controller.ino + protocol.h (parser, smooth motion)
  test/             host tests (g++)
cad/
  Robot_Arm_Assembly.step   stl/   cad-source/ (arm_cad.py, render_arm.py)
docs/           simulation GIF, CAD render, wiring diagram (+ script)
```

## Author

**Hussain Zia**, Mechatronics Engineering, Karachi · [github.com/hussainzia](https://github.com/hussainzia)

AI assistance (Claude) was used while writing the code, the CAD script and this documentation.

## License

MIT for the code, CAD and documentation in this repository; see [LICENSE](LICENSE).
YOLO detection uses [Ultralytics](https://github.com/ultralytics/ultralytics), which is AGPL-3.0 and installed separately. See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
