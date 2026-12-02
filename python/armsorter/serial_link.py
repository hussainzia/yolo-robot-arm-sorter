"""
USB serial link to the Arduino firmware (firmware/arm_controller).

Protocol (one line each, 115200 baud):
  M b s e w g   move all five servos to these angles (the firmware moves them smoothly)
  H             go to the home pose
  ?             report the current angles
The firmware answers "OK" when a move has finished, or "ERR <reason>".
"""
import time

from . import config as C


def move_command(angles):
    if len(angles) != 5:
        raise ValueError("need 5 angles")
    for name, v, lo, hi in zip(C.SERVO_NAMES, angles, C.SERVO_MIN, C.SERVO_MAX):
        if not lo <= int(v) <= hi:
            raise ValueError(f"{name} angle {v} outside {lo}-{hi}")
    return "M " + " ".join(str(int(v)) for v in angles) + "\n"


class ArmLink:
    def __init__(self, port, baud=115200, timeout=10.0):
        import serial                                  # pip install pyserial
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.timeout = timeout
        time.sleep(2.0)                                # the Arduino resets when the port opens
        self.ser.reset_input_buffer()

    def _wait_ok(self):
        end = time.monotonic() + self.timeout
        while time.monotonic() < end:
            line = self.ser.readline().decode(errors="ignore").strip()
            if line == "OK":
                return
            if line.startswith("ERR"):
                raise RuntimeError(f"arm: {line}")
        raise TimeoutError("arm did not answer")

    def move(self, angles):
        self.ser.write(move_command(angles).encode())
        self._wait_ok()

    def home(self):
        self.ser.write(b"H\n")
        self._wait_ok()

    def close(self):
        self.ser.close()
