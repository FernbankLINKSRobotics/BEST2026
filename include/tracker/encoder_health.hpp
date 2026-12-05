// encoder_health.hpp -- decides, while the program runs, whether the RIGHT IR wheel encoder can be trusted.
// Pure C++ (no PROS): main.cpp and test/host_sim.cpp both use it.
//
// Why (ir_test captures, Dec 5 2026): the right receiver (E/F) never changed in three bench captures (digital 0,
// analog a flat 2098-2099, count 0) while the left counted every stripe. Feeding that dead wheel as "both encoders"
// tells the auto the right wheel is standing still: a hard turn that never happened, so the heading estimate is wrong
// and the plate misses. So the right encoder is used ONLY once it has proven itself, and is dropped for good if it
// stays still while it is being driven and the left wheel turns.
//   ALIVE: the right count has moved ENC_ALIVE_EDGES since the program started (a quarter turn).
//   DEAD : the right motor was driven (|mV| > DEADBAND_MV) the whole time the left wheel counted ENC_DEAD_EDGES
//          (one wheel turn) and the right count did not move once. Latched for the rest of the program.
// Until it is ALIVE (and whenever it is DEAD) the auto runs on the left encoder alone (feedOdometryLeftOnly).
#pragma once
#include <cmath>
#include <cstdlib>
#include "config.hpp"

namespace trk {

struct EncoderHealth {
  bool rightAlive = false, rightDead = false;
  bool justDied = false;          // true for the one update() call that latched DEAD (for a driver warning)
  bool started = false;
  long r0 = 0;                    // right count at the start (for ALIVE)
  long lRef = 0, rRef = 0;        // counts when the current "right driven, right still" span began

  bool useRight() const { return rightAlive && !rightDead; }

  // Call every loop with both counts and the right motor command just sent.
  void update(long nl, long nr, double rightMv) {
    justDied = false;
    if (!started) { started = true; r0 = nr; lRef = nl; rRef = nr; }
    if (!rightAlive && std::labs(nr - r0) >= cfg::ENC_ALIVE_EDGES) rightAlive = true;
    if (rightDead) return;
    const bool rightDriven = std::fabs(rightMv) > cfg::DEADBAND_MV;
    if (nr != rRef || !rightDriven) { lRef = nl; rRef = nr; return; }   // right moved, or not asked to: restart
    if (std::labs(nl - lRef) >= cfg::ENC_DEAD_EDGES) { rightDead = true; justDied = true; }
  }
};

}  // namespace trk
