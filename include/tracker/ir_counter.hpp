// ir_counter.hpp -- edge counter for one BEST IR sensor reading a printed stripe decal on a drive wheel.
// Pure C++ (no PROS): the robot program and ir_test both feed it raw readings, so the bench test exercises
// exactly the counting the match program uses.
//   DIGITAL mode: the 3-wire port reads 0 / 1.
//   ANALOG mode : the port reads 0..4095; the counter learns the darkest / brightest values it has seen and
//                 thresholds at the middle with hysteresis (1/8 of the span each side), and only once
//                 the span is at least IR_MIN_SPAN (enough contrast to trust).
// SPEED LIMIT (config.hpp IR_MAX_WHEEL_RPM): with the spot sitting on a black/white boundary the reading flickers;
// that used to count "turns" faster than the motor can spin. Now an edge is counted only when
//   1) the new reading has stayed put for IR_MIN_STABLE_MS (anything shorter = faster than 2x the motor's free
//      speed: flicker, ignored and tallied in `flicker`),
//   2) it differs from the last COUNTED reading (a flicker burst that ends where it started adds nothing), and
//   3) at least IR_MIN_EDGE_MS have passed since the last counted edge (no faster than the motor's free speed; a
//      sooner edge waits for its turn, so real motion is never lost, only delayed by up to a few ms).
// Single channel = no direction: the caller passes the sign of the wheel's last motor command.
#pragma once
#include "config.hpp"

namespace trk {

struct EdgeCounter {
  bool analog = cfg::IR_ANALOG;
  long count = 0;          // edges (signed by dirSign)
  long flicker = 0;        // reading changes ignored as too fast to be real (diagnostic)
  int raw = 0;             // last raw reading
  int mn = 4095, mx = 0;   // analog: darkest / brightest seen
  bool state = false, haveState = false;   // the current (thresholded) reading
  bool counted = false;    // the reading the count stands at (last counted edge)
  long tState = 0;         // ms: when `state` last changed
  long tCount = -1000000;  // ms: when the last edge was counted
  long samples = 0;        // feeds so far (the clock when no time is given: 1 feed = 1 ms)

  void resetLearning() { mn = 4095; mx = 0; haveState = false; }
  int span() const { return mx > mn ? mx - mn : 0; }
  bool ready() const { return !analog || span() >= cfg::IR_MIN_SPAN; }

  // Feed one raw reading taken at nowMs (pros::millis(); leave out to count 1 ms per feed).
  // Returns +-1 when an edge is counted, else 0.
  int feed(int v, int dirSign, long nowMs = -1) {
    if (nowMs < 0) nowMs = samples;
    ++samples;
    raw = v;
    bool s;
    if (!analog) {
      s = v != 0;
    } else {
      if (v < mn) mn = v;
      if (v > mx) mx = v;
      if (span() < cfg::IR_MIN_SPAN) return 0;           // not enough contrast yet
      const int mid = (mx + mn) / 2, hyst = span() / 8;
      if (!haveState) s = v > mid;
      else s = state ? (v > mid - hyst) : (v > mid + hyst);
    }
    if (!haveState) { state = counted = s; haveState = true; tState = nowMs; return 0; }
    if (s != state) {                                    // the reading changed
      if (nowMs - tState < cfg::IR_MIN_STABLE_MS) ++flicker;   // the one it leaves was too short to be a band
      state = s; tState = nowMs;
    }
    if (state == counted) return 0;                      // back where the count stands: nothing to count
    if (nowMs - tState < cfg::IR_MIN_STABLE_MS) return 0; // not steady long enough yet
    if (nowMs - tCount < cfg::IR_MIN_EDGE_MS) return 0;   // would beat the motor's free speed: wait
    counted = state; tCount = nowMs;
    const int e = dirSign >= 0 ? 1 : -1;
    count += e;
    return e;
  }
};

}  // namespace trk
