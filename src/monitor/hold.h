// Joint envelope and hold state. Pure C++ so tests/ can run it on a PC.
// Limits = follower calibration of 2026-11-27 (my_follower.json). Recalibrating means editing and reflashing.
// wrist_roll is calibrated 0..4095 (full turn), so its reading wraps 4095 <-> 0 and a goal can jump a whole
// turn. Recentered on 2026-11-27, its physical stops read about 172 and 3976; the limit sits 150 ticks
// inside each, so a clamped goal (forwarded as the limit) stops short of the stop, and a wrap is a violation.
#pragma once
#include <stdint.h>

struct Range { int lo, hi; };
static const Range JOINT[7] = {{0, 0}, {728, 3472}, {802, 3192}, {916, 3128}, {794, 2848}, {322, 3826}, {2034, 3549}};
// A goal up to SLACK ticks past JOINT is forwarded clamped to JOINT; further out is a violation and holds.
// LeRobot's default degree mode does not clamp goals: measured 2026-11-25, this leader's calibrated ends ask
// for up to 57 ticks past the follower's shoulder_lift range. 80 ticks = 7 degrees.
// The leader's wrist travels further than the follower's (measured 2026-11-27): wrist_flex asks 150 ticks past
// both ends, wrist_roll's stops ask 185 / 112 past the limits above. Those two get 200 (18 degrees); a wrap
// (goal near 0 or 4095) still lands outside and holds.
static const int SLACK[7] = {0, 80, 80, 80, 200, 200, 80};
static const uint32_t RELEASE_MS = 500;        // only safe goals for this long end a hold

inline bool goalOk(uint8_t id, int g) { return g >= JOINT[id].lo - SLACK[id] && g <= JOINT[id].hi + SLACK[id]; }
inline int clampGoal(uint8_t id, int g) { return g < JOINT[id].lo ? JOINT[id].lo : g > JOINT[id].hi ? JOINT[id].hi : g; }

// First joint in a SYNC WRITE Goal_Position packet (already checked by checkPacket) that is out of range, or 0.
inline uint8_t unsafeJoint(const uint8_t *p, int n) {
  for (int i = 7; i + 2 < n - 1; i += 3)
    if (!goalOk(p[i], p[i + 1] | p[i + 2] << 8)) return p[i];
  return 0;
}

// Clamp every goal in a SYNC WRITE Goal_Position packet to JOINT and fix the checksum.
inline void clampPacket(uint8_t *p, int n) {
  uint8_t sum = 0;
  for (int i = 7; i + 2 < n - 1; i += 3) {
    int g = clampGoal(p[i], p[i + 1] | p[i + 2] << 8);
    p[i + 1] = g & 0xFF; p[i + 2] = g >> 8;
  }
  for (int i = 2; i < n - 1; i++) sum += p[i];
  p[n - 1] = ~sum;
}

// Speed and oscillation, per joint (goals after range clamping).
// Measured 2026-11-28, fast teleop: largest step 56 ticks per goal packet (16.9 ms apart, ~290 deg/s, the servo's
// own top speed); up to 7 direction reversals per second of at least 40 ticks (wrist_flex, ~3.5 Hz).
// - Speed is SLEWED, never held: each forwarded goal moves at most STEP_BASE + STEP_RATE * ms (dt capped at
//   STEP_DT_MAX) from the last forwarded one, 98 ticks at 17 ms. That is above what the servo can do, so teleop
//   never notices (the unpowered leader can be flicked faster than the follower can follow anyway), while a
//   sudden jump, from an attacker or after a hold, becomes a bounded ramp. Speed, acceleration and torque
//   registers, the ways to make the servo itself faster, are blocked by policy.h.
// - Oscillation holds: more than OSC_MAX reversals of at least OSC_AMP ticks within OSC_WINDOW ms (6 Hz and up).
static const int STEP_BASE = 30, STEP_RATE = 4;         // ticks, ticks per ms
static const uint32_t STEP_DT_MAX = 20;          // a gap in the stream is no head start
static const int OSC_AMP = 40, OSC_MAX = 12;
static const uint32_t OSC_WINDOW = 1000;
enum Why : uint8_t { WHY_OK, WHY_RANGE, WHY_OSC };
static const char *const WHY_NAME[] = {"-", "range", "osc"};

struct Track {                                  // one joint
  bool init = false;                            // host stream: oscillation tracking
  int ext = 0;                                  // furthest point of the current stroke
  int8_t dir = 0;
  uint32_t rev[OSC_MAX] = {};
  uint8_t head = 0, nrev = 0;
  int fwd = 0;                                  // forwarded side: last goal sent, and when
  uint32_t tf = 0;
  uint32_t slewed = 0;                          // goals shortened

  bool reverses(int g) const { return (dir == 1 && ext - g > OSC_AMP) || (dir == -1 && g - ext > OSC_AMP); }
  Why check(int g, uint32_t now) const {
    if (init && reverses(g)) {
      int recent = 0;
      for (int k = 0; k < nrev; k++) recent += now - rev[k] < OSC_WINDOW;
      if (recent + 1 > OSC_MAX) return WHY_OSC;
    }
    return WHY_OK;
  }
  void observe(int g, uint32_t now) {           // every goal of the stream, forwarded or dropped
    if (!init) { init = true; ext = g; dir = 0; fwd = g; tf = now; return; }
    if (reverses(g)) {
      rev[head] = now; head = (head + 1) % OSC_MAX; if (nrev < OSC_MAX) nrev++;
      dir = -dir; ext = g;
    } else if (dir >= 0 && g > ext) { ext = g; dir = 1; }
    else if (dir <= 0 && g < ext) { ext = g; dir = -1; }
  }
  int forward(int g, uint32_t now) {            // the goal actually sent for stream goal g
    uint32_t dt = now - tf; if (dt > STEP_DT_MAX) dt = STEP_DT_MAX;
    int step = STEP_BASE + STEP_RATE * (int)dt;
    if (g > fwd + step) { g = fwd + step; slewed++; }
    else if (g < fwd - step) { g = fwd - step; slewed++; }
    fwd = g; tf = now;
    return g;
  }
  void held(int pos, uint32_t now) { fwd = pos; tf = now; }   // resume from where the joint was held
};
static Track track[7];
inline uint32_t slewTotal() { uint32_t n = 0; for (auto &t : track) n += t.slewed; return n; }

// First joint whose (clamped) goal starts an oscillation, or 0.
inline uint8_t motionBad(const uint8_t *p, int n, uint32_t now, Why &why) {
  for (int i = 7; i + 2 < n - 1; i += 3) {
    uint8_t id = p[i];
    Why w = track[id].check(clampGoal(id, p[i + 1] | p[i + 2] << 8), now);
    if (w != WHY_OK) { why = w; return id; }
  }
  return 0;
}
// Every goal packet, after the checks, forwarded or not.
inline void observePacket(const uint8_t *p, int n, uint32_t now) {
  for (int i = 7; i + 2 < n - 1; i += 3) track[p[i]].observe(clampGoal(p[i], p[i + 1] | p[i + 2] << 8), now);
}
// A packet about to be forwarded (already clamped): slew each goal, fix the checksum.
inline void forwardPacket(uint8_t *p, int n, uint32_t now) {
  uint8_t sum = 0;
  for (int i = 7; i + 2 < n - 1; i += 3) {
    int g = track[p[i]].forward(p[i + 1] | p[i + 2] << 8, now);
    p[i + 1] = g & 0xFF; p[i + 2] = g >> 8;
  }
  for (int i = 2; i < n - 1; i++) sum += p[i];
  p[n - 1] = ~sum;
}

struct Hold {
  bool on = false, timing = false;
  uint32_t t0 = 0;
  uint32_t count = 0;                          // holds entered
  // Returns true if the goal may be forwarded.
  bool goal(bool safe, uint32_t now) {
    if (!safe) { count += !on; on = true; timing = false; return false; }
    if (!on) return true;
    if (!timing) { timing = true; t0 = now; return false; }
    if (now - t0 < RELEASE_MS) return false;
    on = timing = false;
    return true;
  }
};
