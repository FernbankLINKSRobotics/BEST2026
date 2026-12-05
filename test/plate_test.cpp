// plate_test.cpp -- checks the hanging-plate numbers in config.hpp agree with the geometry.
// g++ -std=c++17 -O2 -I../include plate_test.cpp -o plate_test && ./plate_test
#include <cstdio>
#include <cmath>
#include "tracker/plate_geom.hpp"
using namespace trk;
int main() {
  int fails = 0;
  auto row = [](const char* n, double a) {
    const PlatePos h = plateHook(a), b = plateBottom(a);
    std::printf("  %-22s arm %+6.1f: stem X %5.2f  hook Z %5.2f  plate bottom Z %5.2f  rim top Z %5.2f\n", n, a, h.x, h.z, b.z,
                b.z + cfg::PLATE_RIM_H_IN);
  };
  std::printf("hook %.2f in ahead of / %.2f in below axle 3, plate hangs %.2f in, table top %.3f in\n",
              cfg::PLATE_HOOK_AHEAD_OF_AXLE3_IN, cfg::PLATE_HOOK_BELOW_AXLE3_IN, cfg::PLATE_HANG_IN, cfg::TABLE_TOP_Z_IN);
  row("level (measured 24.27)", 0.0);
  row("PLATE CARRY (driver)", cfg::ARM_PLATE_CARRY_DEG);
  row("AUTO CARRY", cfg::ARM_AUTO_CARRY_DEG);
  row("AUTO PLACE", cfg::ARM_AUTO_PLACE_DEG);
  row("AUTO RELEASE", cfg::ARM_AUTO_RELEASE_DEG);
  const double b0 = plateBottom(0).x;
  if (std::fabs(b0 - cfg::PLATE_STEM_X_AT_LEVEL_IN) > 0.01) { std::printf("FAIL level X\n"); ++fails; }
  const double place = plateBottom(cfg::ARM_AUTO_PLACE_DEG).z, carry = plateBottom(cfg::ARM_AUTO_CARRY_DEG).z;
  const double rel = plateHook(cfg::ARM_AUTO_RELEASE_DEG).z;
  std::printf("  angle for bottom on the table: %+.2f deg (config %+.1f)\n", armDegForPlateBottom(cfg::TABLE_TOP_Z_IN), cfg::ARM_AUTO_PLACE_DEG);
  if (std::fabs(place - cfg::TABLE_TOP_Z_IN) > 0.1) { std::printf("FAIL: place angle does not set the plate on the table\n"); ++fails; }
  if (carry - cfg::TABLE_TOP_Z_IN < 0.5) { std::printf("FAIL: carry too low to clear the table top\n"); ++fails; }
  if (std::fabs(carry + cfg::PLATE_RIM_H_IN - cfg::PLATE_CARRY_Z_IN) > 0.1) { std::printf("FAIL: PLATE_CARRY_Z_IN\n"); ++fails; }
  if (cfg::TABLE_TOP_Z_IN + cfg::PLATE_HANG_IN - rel < 0.25) { std::printf("FAIL: release does not drop the fork off the cap\n"); ++fails; }
  if (std::fabs(plateHook(cfg::ARM_AUTO_PLACE_DEG).x - cfg::PLACE_X_IN) > 0.1) { std::printf("FAIL: PLACE_X_IN\n"); ++fails; }
  if (std::fabs(cfg::TABLE_TOP_Z_IN - cfg::TABLE_TAG_Z_IN) > 1e-9) { std::printf("FAIL: table heights differ\n"); ++fails; }
  std::printf(fails ? "FAILED %d\n" : "ALL PASSED\n", fails);
  return fails;
}
