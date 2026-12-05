// pot_check.cpp -- prints the pot tables against the Dec 2026 pot_test readings (set 3, arm pot rubber-banded).
// g++ -std=c++17 -I../include pot_check.cpp -o pot_check && ./pot_check
#include <initializer_list>
#include <cstdio>
#include "tracker/arm_control.hpp"
using namespace arm;
int main() {
  int bad = 0;
  struct { const char* n; double raw; double expect; } A[] = {{"level", 2580.5, 0}, {"vertical", 1126.5, 90}, {"full bottom", 4014, -75.5},
    {"limit down 4010", 4010, NAN}, {"band flip 2326", 2326, NAN}, {"start 494", 494, NAN}, {"stow 30", 30, NAN},
    {"limit back 22", 22, NAN}, {"full back 20", 20, NAN}};
  std::printf("ARM raw -> deg\n");
  for (auto& a : A) {
    const double d = armDegFromRaw(a.raw);
    const bool off = !std::isnan(a.expect) && std::fabs(d - a.expect) >= 0.5;
    bad += off;
    std::printf("  %-20s %7.1f -> %+7.2f deg %s\n", a.n, a.raw, d, std::isnan(a.expect) ? "" : (off ? "(OFF vs truth)" : "(measured)"));
  }
  std::printf("  ARM_MIN %.2f  ARM_MAX %.2f  STOW %.2f  START %.2f  band flip %.2f\n", cfg::ARM_MIN_DEG, cfg::ARM_MAX_DEG,
              cfg::ARM_STOW_DEG, cfg::ARM_START_DEG, cfg::ARM_BAND_FLIP_DEG);
  // presets parked within 2 deg of the rubber band's flip sit where the arm pot gear floats in its play
  struct { const char* n; double deg; } P[] = {{"PLATE CARRY", cfg::ARM_PLATE_CARRY_DEG}, {"PLATE CHECK", cfg::ARM_PLATE_CHECK_DEG},
    {"DOOR OPEN", cfg::ARM_DOOR_OPEN_DEG}, {"TOP3 BREAD", cfg::ARM_TOP3_BREAD_DEG}, {"MEAT L2", cfg::ARM_MEAT_L2_DEG},
    {"LEVEL1", cfg::ARM_LEVEL1_DEG}, {"AUTO CARRY", cfg::ARM_AUTO_CARRY_DEG}, {"AUTO PLACE", cfg::ARM_AUTO_PLACE_DEG},
    {"CAMCHECK", cfg::ARM_CAMCHECK_DEG}};
  for (auto& p : P)
    if (std::fabs(p.deg - cfg::ARM_BAND_FLIP_DEG) < 2.0)
      std::printf("  WARNING: preset %s (%+.1f deg) is within 2 deg of the band flip (%+.1f): pot reading floats there\n",
                  p.n, p.deg, cfg::ARM_BAND_FLIP_DEG);
  struct { const char* n; double arm, fj, expect; } F[] = {
    {"arm level, fork level", 2580.5, 1339.5, 0}, {"arm level, fork down", 2580.5, 40, -90}, {"arm level, fork up", 2580.5, 2794.5, 90},
    {"arm level, fork stop 13", 2580.5, 13, NAN}, {"arm level, fork vs brace", 2580.5, 3460, NAN},
    {"arm UP, fork level fwd", 1126.5, 1470.5, 0}, {"arm UP, fork plumb", 1126.5, 2933.5, 90}, {"arm UP, fork down brace", 1126.5, 631, NAN},
    {"arm UP, fork back (max)", 1126.5, 4080, NAN},
    {"arm BOTTOM, fork level", 4014, 1257.5, 0}, {"arm BOTTOM, fork vs brace", 4014, 2145, NAN},
    {"arm BACK, fork level", 20, 1760, 0},
    {"START pose", 494.5, 1484.5, NAN}, {"START, fork vs brace", 494.5, 1142.5, NAN}};
  std::printf("FLAPJACK raw -> ground angle\n");
  for (auto& f : F) {
    const double a = armDegFromRaw(f.arm), g = fjGroundFromRaw(f.fj, a);
    double lo, hi; fjGroundLimits(a, lo, hi);
    const bool off = !std::isnan(f.expect) && std::fabs(g - f.expect) >= 3;
    // a measured reachable pose (truth given) must be inside the allowed range, except the floor stop itself
    const bool outside = !std::isnan(f.expect) && f.arm < 4000 && (g < lo - 0.5 || g > hi + 0.5);
    bad += off + outside;
    std::printf("  %-26s arm %+6.1f  fork %+7.1f deg %-14s | allowed %+6.1f .. %+6.1f%s\n", f.n, a, g,
                std::isnan(f.expect) ? "" : (off ? "(OFF vs truth)" : "(ok vs truth)"), lo, hi, outside ? "  NOT ALLOWED" : "");
  }
  for (double a : {-75.0, -40.0, -12.0, 0.0, 15.7, 45.0, 90.0, 129.2, 145.0, 158.0}) {
    double lo, hi; fjGroundLimits(a, lo, hi);
    std::printf("  arm %+6.1f: fork allowed %+6.1f .. %+6.1f\n", a, lo, hi);
  }
  std::printf(bad ? "FAILED %d\n" : "ALL PASSED\n", bad);
  return bad;
}
