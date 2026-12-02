// YOLO Robot Arm Sorter - Arduino Uno / Nano firmware
// Author: Hussain Zia
//
// Receives servo angles from the PC (python/sorter.py) over USB and moves
// the five servos smoothly. See protocol.h for the commands.
//
// Wiring (see docs/wiring_diagram.png):
//   base D3, shoulder D5, elbow D6, wrist D9, gripper D10
//   Servos are powered from a separate 5-6 V, 3 A+ supply. Join its GND to the Arduino GND.
//   Never power the MG996R servos from the Arduino 5V pin.

#include <Servo.h>
#include "protocol.h"

const uint8_t PINS[arm::N] = {3, 5, 6, 9, 10};
const float MAX_STEP_DEG = 1.5;        // per tick: ~75 deg/s, smooth and safe
const unsigned long TICK_MS = 20;

Servo servos[arm::N];
arm::Motion motion;
bool replyWhenDone = false;
char line[48];
uint8_t len = 0;

void writeServos() {
  for (int i = 0; i < arm::N; i++) servos[i].write((int)(motion.pos[i] + 0.5f));
}

void printAngles() {
  Serial.print("A");
  for (int i = 0; i < arm::N; i++) { Serial.print(' '); Serial.print((int)(motion.pos[i] + 0.5f)); }
  Serial.println();
}

void handle(const char* text) {
  arm::Command cmd;
  arm::Error err = arm::parse(text, cmd);
  if (err == arm::EMPTY) return;
  if (err != arm::OK) { Serial.print("ERR "); Serial.println(arm::errorText(err)); return; }
  if (cmd.kind == arm::STATUS) { printAngles(); return; }
  motion.moveTo(cmd.kind == arm::HOME ? arm::HOME_DEG : cmd.angle, MAX_STEP_DEG);
  replyWhenDone = true;
}

void setup() {
  Serial.begin(115200);
  motion.begin(arm::HOME_DEG);
  for (int i = 0; i < arm::N; i++) {
    servos[i].write(arm::HOME_DEG[i]);   // set the start angle before attaching: no jump at power-up
    servos[i].attach(PINS[i]);
  }
  Serial.println("READY");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line[len] = '\0';
      handle(line);
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = c;
    }
  }

  static unsigned long last = 0;
  if (millis() - last >= TICK_MS) {
    last = millis();
    motion.step();
    writeServos();
    if (replyWhenDone && motion.done()) {
      replyWhenDone = false;
      Serial.println("OK");
    }
  }
}
