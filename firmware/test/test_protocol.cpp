// Host tests for protocol.h (no Arduino needed):
//   g++ -std=c++11 -Wall -Wextra -I../arm_controller test_protocol.cpp -o test_protocol && ./test_protocol
#include <math.h>
#include <stdio.h>

#include "protocol.h"

static int failures = 0;
#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); failures++; } \
  } while (0)

int main() {
  arm::Command c;

  CHECK(arm::parse("M 90 100 80 45 30", c) == arm::OK);
  CHECK(c.kind == arm::MOVE && c.angle[0] == 90 && c.angle[4] == 30);
  CHECK(arm::parse("  m 0 15 0 0 20\r", c) == arm::OK);           // lower case, Windows line ending
  CHECK(arm::parse("H", c) == arm::OK && c.kind == arm::HOME);
  CHECK(arm::parse("?", c) == arm::OK && c.kind == arm::STATUS);
  CHECK(arm::parse("", c) == arm::EMPTY);
  CHECK(arm::parse("X 1 2", c) == arm::UNKNOWN);
  CHECK(arm::parse("M 90 100 80 45", c) == arm::COUNT);           // too few
  CHECK(arm::parse("M 90 100 80 45 30 1", c) == arm::COUNT);      // too many
  CHECK(arm::parse("M 90 100.5 80 45 30", c) == arm::COUNT);      // not whole numbers
  CHECK(arm::parse("M 90 10 80 45 30", c) == arm::RANGE);         // shoulder below 15
  CHECK(arm::parse("M 90 100 80 45 170", c) == arm::RANGE);       // gripper above 110

  // Smooth motion: all joints arrive together, never overshoot, max step respected.
  arm::Motion m;
  m.begin(arm::HOME_DEG);
  int target[arm::N] = {30, 60, 150, 100, 100};
  m.moveTo(target, 1.5f);
  float prev[arm::N];
  for (int i = 0; i < arm::N; i++) prev[i] = m.pos[i];
  int ticks = 0;
  while (m.step()) {
    ticks++;
    for (int i = 0; i < arm::N; i++) {
      float lo = fminf(arm::HOME_DEG[i], target[i]), hi = fmaxf(arm::HOME_DEG[i], target[i]);
      CHECK(m.pos[i] >= lo - 1e-3 && m.pos[i] <= hi + 1e-3);
      CHECK(fabsf(m.pos[i] - prev[i]) <= 1.5f * 1.5f + 1e-3);   // eased peak speed is 1.5x the average
      prev[i] = m.pos[i];
    }
  }
  CHECK(m.done());
  CHECK(ticks + 1 == 47);                                          // longest move (gripper 70 deg) at 1.5 deg/tick
  for (int i = 0; i < arm::N; i++) CHECK(fabsf(m.pos[i] - target[i]) < 1e-4);

  m.moveTo(target, 1.5f);                                          // already there: finishes at once
  CHECK(m.done() && !m.step());

  if (failures == 0) printf("all protocol tests passed\n");
  return failures ? 1 : 0;
}
