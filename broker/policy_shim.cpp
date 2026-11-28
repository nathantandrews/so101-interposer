// C wrapper so broker.py runs the exact policy and envelope the Pico runs.
//   g++ -O2 -shared -fPIC -o broker/libpolicy.so broker/policy_shim.cpp
#include "../src/monitor/policy.h"
#include "../src/monitor/hold.h"

static Hold hold;
extern "C" {
int check_packet(const uint8_t *p, int n) { return checkPacket(p, n); }
int unsafe_joint(const uint8_t *p, int n) { return unsafeJoint(p, n); }
// oscillation: returns the joint (0 = fine); *why gets hold.h's Why
int motion_bad(const uint8_t *p, int n, uint32_t now_ms, int *why) {
  Why w = WHY_OK; uint8_t j = motionBad(p, n, now_ms, w); *why = w; return j;
}
void observe_packet(const uint8_t *p, int n, uint32_t now_ms) { observePacket(p, n, now_ms); }
void forward_packet(uint8_t *p, int n, uint32_t now_ms) { forwardPacket(p, n, now_ms); }
// the broker cannot read positions: on a hold it eases from the last goal it forwarded
void broker_held(void) { for (int id = 1; id <= 6; id++) if (track[id].init) track[id].held(track[id].fwd, 0); }
void clamp_packet(uint8_t *p, int n) { clampPacket(p, n); }
int hold_goal(int safe, uint32_t now_ms) { return hold.goal(safe, now_ms); }
int hold_on() { return hold.on; }
uint32_t hold_count() { return hold.count; }
const char *verdict_name(int v) { return VERDICT_NAME[v]; }
uint32_t slew_total() { return slewTotal(); }
}
