// plate_geom.hpp -- where the hanging plate is for a given arm angle (config.hpp "PLATE HOLDER").
// The FlapJack is kept level, so the hook (where the stem's cap sits on the fork) is a fixed offset from axle 3,
// and the plate hangs straight below the hook. Pure C++ (no PROS).
#pragma once
#include <cmath>
#include "config.hpp"
#include "geometry.hpp"

namespace trk {

struct PlatePos { double x, y, z; };   // robot frame [in]

// Hook point (stem centre at the fork's top surface) for arm angle armDeg (0 = level, + = up).
inline PlatePos plateHook(double armDeg) {
  const double a = deg2rad(armDeg);
  return {cfg::ARM_PIVOT_X_IN + cfg::FOREARM_LEN_IN * std::cos(a) + cfg::PLATE_HOOK_AHEAD_OF_AXLE3_IN, cfg::PLATE_HOOK_Y_IN,
          cfg::ARM_PIVOT_Z_IN + cfg::FOREARM_LEN_IN * std::sin(a) - cfg::PLATE_HOOK_BELOW_AXLE3_IN};
}
// Bottom centre of the hanging plate.
inline PlatePos plateBottom(double armDeg) { PlatePos h = plateHook(armDeg); h.z -= cfg::PLATE_HANG_IN; return h; }
// Arm angle that puts the plate bottom at height z (NaN if out of reach).
inline double armDegForPlateBottom(double z) {
  const double s = (z + cfg::PLATE_HANG_IN + cfg::PLATE_HOOK_BELOW_AXLE3_IN - cfg::ARM_PIVOT_Z_IN) / cfg::FOREARM_LEN_IN;
  return std::fabs(s) <= 1.0 ? rad2deg(std::asin(s)) : NAN;
}

}  // namespace trk
