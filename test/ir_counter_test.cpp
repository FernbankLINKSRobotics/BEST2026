// ir_counter_test.cpp -- laptop check of tracker/ir_counter.hpp (the edge counter the robot and ir_test share).
// g++ -std=c++17 -O2 -I../include ir_counter_test.cpp -o ir_counter_test && ./ir_counter_test
// Simulates one wheel turning N revolutions past a 24-stripe decal, sampled every 1 ms, in DIGITAL and ANALOG
// form, with edge flicker and sensor noise; the count must be 2 x stripes per revolution.
#include <cstdio>
#include <cmath>
#include <random>
#include "tracker/ir_counter.hpp"
using namespace trk;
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
  return static_cast<int>(c.count);
}
int main() {
  std::mt19937 rng(3); int fails = 0;
  const int expect = 2 * cfg::ENC_STRIPES;
  struct { const char* n; bool analog; double rps, noise, flick; } C[] = {
    {"digital, hand speed 0.5 rev/s", false, 0.5, 0, 0}, {"digital, full speed 0.9 rev/s, edge flicker", false, 0.9, 0, 0.5},
    {"analog, clean", true, 0.5, 20, 0}, {"analog, noisy (sd 120) + flicker", true, 0.9, 120, 0.5}};
  for (auto& k : C) {
    const int n = run(k.analog, k.rps, k.noise, k.flick, 5, rng);
    const double perRev = n / 5.0;
    std::printf("  %-44s %6.1f counts/rev (expect %d)\n", k.n, perRev, expect);
    if (std::fabs(perRev - expect) > 1.0) ++fails;
  }
  std::printf(fails ? "FAILED %d\n" : "ALL PASSED\n", fails);
  return fails;
}
