// ir_counter.hpp -- edge counter for one BEST IR sensor reading a printed stripe decal on a drive wheel.
// Pure C++ (no PROS): the robot program and ir_test both feed it raw readings, so the bench test exercises
// exactly the counting the match program uses.
//   DIGITAL mode: the 3-wire port reads 0 / 1; every change of state = one edge.
//   ANALOG mode : the port reads 0..4095; the counter learns the darkest / brightest values it has seen and
//                 counts a crossing of the middle with hysteresis (1/8 of the span each side), and only once
//                 the span is at least IR_MIN_SPAN (enough contrast to trust).
// Both modes need the new state to be seen IR_DEBOUNCE_SAMPLES times in a row (1 ms polling) before it counts,
// which ignores single-sample flicker at a stripe edge.
// Single channel = no direction: the caller passes the sign of the wheel's last motor command.
#pragma once
#include "config.hpp"

namespace trk {

struct EdgeCounter {
  bool analog = cfg::IR_ANALOG;
  long count = 0;          // edges (signed by dirSign)
  int raw = 0;             // last raw reading
  int mn = 4095, mx = 0;   // analog: darkest / brightest seen
  bool state = false, haveState = false;
  int pendingN = 0;        // samples the opposite state has been seen in a row

  void resetLearning() { mn = 4095; mx = 0; haveState = false; pendingN = 0; }
  int span() const { return mx > mn ? mx - mn : 0; }
  bool ready() const { return !analog || span() >= cfg::IR_MIN_SPAN; }

  // Feed one raw reading. Returns +-1 when an edge is counted, else 0.
  int feed(int v, int dirSign) {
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
    if (!haveState) { state = s; haveState = true; return 0; }
    if (s == state) { pendingN = 0; return 0; }
    if (++pendingN < cfg::IR_DEBOUNCE_SAMPLES) return 0;
    state = s; pendingN = 0;
    const int e = dirSign >= 0 ? 1 : -1;
    count += e;
    return e;
  }
};

}  // namespace trk
