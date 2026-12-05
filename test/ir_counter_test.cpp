// ir_counter_test.cpp -- laptop check of tracker/ir_counter.hpp (the edge counter the robot and ir_test share).
// g++ -std=c++17 -O2 -I../include ir_counter_test.cpp -o ir_counter_test && ./ir_counter_test
// Simulates one wheel turning N revolutions past a 24-stripe decal, sampled every 1 ms, in DIGITAL and ANALOG
// form, with edge flicker and sensor noise; the count must be 2 x stripes per revolution. Then the SPEED LIMIT
// (config.hpp IR_MAX_WHEEL_RPM): a wheel parked on a black/white boundary that flickers must not count, and no
// input may ever count faster than the motor's free speed.
#include <cstdio>
#include <cmath>
#include <random>
#include <cstdlib>
#include "tracker/ir_counter.hpp"
using namespace trk;
static int fails = 0;
static void check(bool ok, const char* what, double got, const char* unit) {
  std::printf("  %s  %-58s %8.1f %s\n", ok ? "ok  " : "FAIL", what, got, unit);
  if (!ok) ++fails;
}
static int run(bool analog, double revPerS, double noise, double flicker, int revs, std::mt19937& rng) {
  std::normal_distribution<double> N(0, 1); std::uniform_real_distribution<double> U(0, 1);
  EdgeCounter c; c.analog = analog;
  const double T = revs / revPerS; double phase = U(rng);           // start somewhere inside a band
  for (double t = 0; t < T; t += 0.001) {
    const double pos = phase + t * revPerS * 2 * cfg::ENC_STRIPES;  // band index
    bool dark = (static_cast<long>(std::floor(pos)) % 2) == 0;
    const double frac = pos - std::floor(pos);
    if ((frac < 0.03 || frac > 0.97) && U(rng) < flicker) dark = !dark;   // ragged edge
    int v = analog ? static_cast<int>((dark ? 900 : 2600) + noise * N(rng)) : (dark ? 0 : 1);
    c.feed(v, +1);
  }
  for (int k = 0; k < 100; ++k) c.feed(c.raw, +1);                  // let the last edge settle
  return static_cast<int>(c.count);
}
// Digital reading for `ms` 1 ms samples from gen(t); returns the counter.
template <class Gen> static EdgeCounter feedFor(int ms, Gen gen) {
  EdgeCounter c; c.analog = false;
  for (int t = 0; t < ms; ++t) c.feed(gen(t) ? 1 : 0, +1, t);
  return c;
}
int main() {
  std::mt19937 rng(3);
  const int expect = 2 * cfg::ENC_STRIPES;
  const double maxRps = cfg::IR_MAX_WHEEL_RPM / 60.0;
  std::printf("speed limit %.0f rpm: edges at least %.2f ms apart, steady %.2f ms\n", cfg::IR_MAX_WHEEL_RPM,
              cfg::IR_MIN_EDGE_MS, cfg::IR_MIN_STABLE_MS);
  std::printf("== real motion (counts per revolution, expect %d)\n", expect);
  struct { const char* n; bool analog; double rps, noise, flick; } C[] = {
    {"digital, hand speed 0.5 rev/s", false, 0.5, 0, 0},
    {"digital, near free speed (42 rpm), edge flicker", false, 42.0 / 60.0, 0, 0.5},
    {"analog, clean", true, 0.5, 20, 0},
    {"analog, noisy (sd 120) + flicker, near free speed", true, 42.0 / 60.0, 120, 0.5}};
  for (auto& k : C) {
    const double perRev = run(k.analog, k.rps, k.noise, k.flick, 5, rng) / 5.0;
    check(std::fabs(perRev - expect) <= 1.0, k.n, perRev, "counts/rev");
  }

  std::printf("== boundary flicker (wheel parked on a black/white edge, 5 s)\n");
  {
    std::uniform_real_distribution<double> U(0, 1);
    EdgeCounter c = feedFor(5000, [&](int) { return U(rng) < 0.5; });   // random every ms
    // (pure noise can, rarely, hold still for 15 ms -- a real boundary does far less)
    check(std::labs(c.count) <= 2, "random 1 ms flicker: counted edges", (double)c.count, "edges");
    check(c.flicker > 100, "... flicker changes ignored", (double)c.flicker, "changes");
  }
  {  // 10 ms toggling: never steady for IR_MIN_STABLE_MS -> nothing counted
    EdgeCounter c = feedFor(5000, [](int t) { return (t / 10) % 2 == 0; });
    check(c.count == 0, "10 ms toggling (would be 125 rpm): counted edges", (double)c.count, "edges");
  }
  {  // 20 ms toggling: steady long enough, but faster than the motor -> held to the speed limit
    EdgeCounter c = feedFor(5000, [](int t) { return (t / 20) % 2 == 0; });
    const double rpm = c.count / (double)cfg::IR_EDGES_PER_REV / 5.0 * 60.0;
    check(rpm <= cfg::IR_MAX_WHEEL_RPM + 0.5, "20 ms toggling (would be 62 rpm): counted speed", rpm, "rpm");
  }
  {  // a flicker burst that ends on the side it started from adds nothing
    EdgeCounter c = feedFor(2000, [](int t) { return t >= 500 && t < 560 ? (t % 6 < 3) : false; });
    check(c.count == 0, "60 ms burst, ends where it started: counted edges", (double)c.count, "edges");
  }
  {  // a burst that ends on the OTHER side counts exactly once
    EdgeCounter c = feedFor(2000, [](int t) { return t < 500 ? false : t < 560 ? (t % 6 < 3) : true; });
    check(c.count == 1, "60 ms burst, ends on the other side: counted edges", (double)c.count, "edges");
  }
  std::printf("== never faster than the motor\n");
  {
    std::mt19937 r2(11);
    const double perRev = run(false, 1.5 * maxRps, 0, 0.5, 5, r2) / 5.0;   // e.g. pushed by another robot
    const double rpm = perRev * 1.5 * maxRps * 60.0 / cfg::IR_EDGES_PER_REV;
    check(rpm <= cfg::IR_MAX_WHEEL_RPM + 0.5, "wheel at 1.5x free speed: counted speed", rpm, "rpm");
  }
  std::printf(fails ? "FAILED %d\n" : "ALL PASSED\n", fails);
  return fails;
}
