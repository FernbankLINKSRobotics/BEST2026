// pot_check.cpp -- prints the pot tables against the Nov 28 pot_test readings. g++ -std=c++17 -I../include pot_check.cpp -o pot_check && ./pot_check
#include <initializer_list>
#include <cstdio>
#include "tracker/arm_control.hpp"
using namespace arm;
int main() {
  struct { const char* n; double raw; double expect; } A[] = {{"level", 2713.5, 0}, {"vertical", 1170, 90}, {"full bottom", 4078, -75.5},
    {"limit down 4076", 4076, NAN}, {"limit back 15", 15, NAN}, {"stow 25", 25, NAN}, {"start 493", 493, NAN},
    {"play band low 2660", 2660, NAN}, {"play band high 2727", 2727, NAN}};
  std::printf("ARM raw -> deg\n");
  for (auto& a : A) std::printf("  %-20s %7.1f -> %+7.2f deg %s\n", a.n, a.raw, armDegFromRaw(a.raw), std::isnan(a.expect) ? "" : "(measured)");
  std::printf("  ARM_MIN %.2f  ARM_MAX %.2f  STOW %.2f  START %.2f\n", cfg::ARM_MIN_DEG, cfg::ARM_MAX_DEG, cfg::ARM_STOW_DEG, cfg::ARM_START_DEG);
  struct { const char* n; double arm, fj, expect; } F[] = {
    {"arm level, fork level", 2713.5, 1770, 0}, {"arm level, fork down", 2713.5, 338, -90}, {"arm level, fork up", 2713.5, 3269.5, 90},
    {"arm level, fork stop 13", 2713.5, 13, NAN}, {"arm level, fork vs brace", 2713.5, 3955, NAN},
    {"arm UP, fork level", 1170, 1904, 0}, {"arm UP, fork plumb", 1170, 3421.5, 90}, {"arm UP, fork down brace", 1170, 984, NAN},
    {"arm UP, fork 4092", 1170, 4092, NAN},
    {"arm BOTTOM, fork level", 4078, 1724, 0}, {"arm BOTTOM, fork vs brace", 4078, 2639, NAN},
    {"arm BACK, fork plumb", 15, 3476.5, 90}, {"arm BACK, fork down brace", 15, 2384.5, NAN}, {"START pose", 493, 1925, NAN}};
  std::printf("FLAPJACK raw -> ground angle\n");
  int bad = 0;
  for (auto& f : F) {
    const double a = armDegFromRaw(f.arm), g = fjGroundFromRaw(f.fj, a);
    double lo, hi; fjGroundLimits(a, lo, hi);
    const bool off = !std::isnan(f.expect) && std::fabs(g - f.expect) >= 3;
    bad += off;
    std::printf("  %-26s arm %+6.1f  fork %+7.1f deg %-14s | allowed %+6.1f .. %+6.1f\n", f.n, a, g,
                std::isnan(f.expect) ? "" : (off ? "(OFF vs truth)" : "(ok vs truth)"), lo, hi);
  }
  for (double a : {-75.0, -40.0, -12.0, 0.0, 45.0, 90.0, 130.0, 157.0}) { double lo, hi; fjGroundLimits(a, lo, hi); std::printf("  arm %+6.1f: fork allowed %+6.1f .. %+6.1f\n", a, lo, hi); }
  std::printf(bad ? "FAILED %d\n" : "ALL PASSED\n", bad);
  return bad;
}
