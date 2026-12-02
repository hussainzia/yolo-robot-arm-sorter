// protocol.h - command parser and smooth motion for the 5-servo arm.
// Plain C++ with no Arduino calls, so it is unit-tested on a PC (firmware/test).
//
// Commands (one per line, 115200 baud):
//   M b s e w g   move base, shoulder, elbow, wrist, gripper to these angles (degrees)
//   H             go to the home pose
//   ?             print the current angles
// Replies: "OK" when the move has finished, "ERR <reason>" on a bad command.
#pragma once
#include <stdlib.h>
#include <string.h>

namespace arm {

const int N = 5;
// Must match python/armsorter/config.py
const int MIN_DEG[N] = {0, 15, 0, 0, 20};
const int MAX_DEG[N] = {180, 165, 160, 180, 110};
const int HOME_DEG[N] = {90, 120, 120, 90, 30};

enum Kind { NONE, MOVE, HOME, STATUS };
enum Error { OK = 0, EMPTY, UNKNOWN, COUNT, RANGE };

struct Command {
  Kind kind;
  int angle[N];
};

inline const char* errorText(Error e) {
  switch (e) {
    case EMPTY: return "empty line";
    case UNKNOWN: return "unknown command";
    case COUNT: return "need 5 whole-number angles";
    case RANGE: return "angle outside servo limits";
    default: return "";
  }
}

// Parse one line (without the newline). Returns OK and fills cmd, or an error.
inline Error parse(const char* line, Command& cmd) {
  while (*line == ' ' || *line == '\t') line++;
  cmd.kind = NONE;
  if (*line == '\0' || *line == '\r') return EMPTY;
  char c = *line++;
  if (c == 'H' || c == 'h') { cmd.kind = HOME; return OK; }
  if (c == '?') { cmd.kind = STATUS; return OK; }
  if (c != 'M' && c != 'm') return UNKNOWN;

  int got = 0;
  const char* p = line;
  while (true) {
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '\0' || *p == '\r') break;
    char* end;
    long v = strtol(p, &end, 10);
    if (end == p || got == N) return COUNT;           // not a number, or too many numbers
    if (*end != ' ' && *end != '\t' && *end != '\0' && *end != '\r') return COUNT;  // e.g. "12.5"
    if (v < MIN_DEG[got] || v > MAX_DEG[got]) return RANGE;
    cmd.angle[got++] = (int)v;
    p = end;
  }
  if (got != N) return COUNT;
  cmd.kind = MOVE;
  return OK;
}

// Moves all servos together so they start and finish at the same time
// (a straight line in joint space), at most maxStep degrees per tick.
struct Motion {
  float pos[N];
  float start[N];
  int target[N];
  int ticks, tick;

  void begin(const int* home) {
    for (int i = 0; i < N; i++) { pos[i] = start[i] = home[i]; target[i] = home[i]; }
    ticks = tick = 0;
  }

  void moveTo(const int* t, float maxStep) {
    float longest = 0;
    for (int i = 0; i < N; i++) {
      start[i] = pos[i];
      target[i] = t[i];
      float d = t[i] - pos[i];
      if (d < 0) d = -d;
      if (d > longest) longest = d;
    }
    ticks = (int)(longest / maxStep + 0.999f);
    tick = 0;
    if (ticks == 0) for (int i = 0; i < N; i++) pos[i] = target[i];
  }

  // Advance one tick. Returns true while still moving.
  bool step() {
    if (tick >= ticks) return false;
    tick++;
    float k = (float)tick / ticks;
    k = k * k * (3 - 2 * k);                            // ease in and out: gentle on the gears
    for (int i = 0; i < N; i++) pos[i] = start[i] + (target[i] - start[i]) * k;
    return tick < ticks;
  }

  bool done() const { return tick >= ticks; }
};

}  // namespace arm
