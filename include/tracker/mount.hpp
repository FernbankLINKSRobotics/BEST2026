// mount.hpp -- the camera model the robot uses, from config.hpp (auto-calibration > tape measure > old mount model).
// Pure C++ (no PROS). Used by the robot code, the camera test, the simulator and the laptop tests, so
// every program builds the SAME camera model from the same numbers.
#pragma once
#include <cmath>
#include "config.hpp"
#include "geometry.hpp"

namespace trk {

struct LensPos { double x, y, z; };

// Old tee-plug mount (only if CAM_POS_MEASURED = false). side: +1 = LEFT front tee, -1 = RIGHT.
// pitchDeg: + = down. yawDeg: + = turned left.
inline LensPos lensFromMount(int side, double pitchDeg, double yawDeg) {
  const double p = deg2rad(pitchDeg), y = deg2rad(yawDeg);
  const double fwd = cfg::LENS_FWD_OF_PIVOT_IN * std::cos(p) + cfg::LENS_UP_OF_PIVOT_IN * std::sin(p);
  const double up = -cfg::LENS_FWD_OF_PIVOT_IN * std::sin(p) + cfg::LENS_UP_OF_PIVOT_IN * std::cos(p);
  const double pivZ = cfg::PLUG_RIM_Z_IN + cfg::PITCH_PIVOT_ABOVE_RIM_IN;
  return {cfg::TEE_X_IN + fwd * std::cos(y), side * cfg::TEE_Y_IN + fwd * std::sin(y), pivZ + up};
}

inline double camYawDeg(int side) { return side > 0 ? cfg::CAM_YAW_LEFT_DEG : cfg::CAM_YAW_RIGHT_DEG; }

// Measured / nominal camera (ignores the auto-calibration result). This is also the auto-calibration's
// starting point and prior. The tape-measured lens position is mirrored in Y for the other corner.
inline CameraModel cameraNominal(int side = cfg::CAM_SIDE, double pitchDeg = cfg::CAM_PITCH_DEG, double yawDeg = -999.0) {
  if (yawDeg < -900.0) yawDeg = camYawDeg(side);
  LensPos L = lensFromMount(side, pitchDeg, yawDeg);
  if (cfg::CAM_POS_MEASURED) L = {cfg::CAM_X_MEAS_IN, side * std::fabs(cfg::CAM_Y_MEAS_IN), cfg::CAM_HEIGHT_MEAS_IN};
  CameraModel c{cfg::FX, cfg::FY, cfg::CX, cfg::CY, L.z, deg2rad(pitchDeg), L.x, L.y,
                deg2rad(yawDeg), deg2rad(cfg::CAM_ROLL_DEG)};
  return c;
}

// The camera model the robot uses. Called with no pitch / yaw arguments it returns that corner's auto-calibration
// result when one is pasted in config.hpp; otherwise the nominal (tape-measured) model.
inline bool haveAutocal(int side) { return side > 0 ? cfg::CAL_LEFT_VALID : cfg::CAL_RIGHT_VALID; }
inline CameraModel cameraFromConfig(int side = cfg::CAM_SIDE, double pitchDeg = -999.0, double yawDeg = -999.0) {
  if (haveAutocal(side) && pitchDeg < -900.0 && yawDeg < -900.0) {
    if (side > 0)
      return CameraModel{cfg::FX, cfg::FY, cfg::CX, cfg::CY, cfg::CAL_LEFT_Z_IN, deg2rad(cfg::CAL_LEFT_PITCH_DEG), cfg::CAL_LEFT_X_IN,
                         cfg::CAL_LEFT_Y_IN, deg2rad(cfg::CAL_LEFT_YAW_DEG), deg2rad(cfg::CAL_LEFT_ROLL_DEG)};
    return CameraModel{cfg::FX, cfg::FY, cfg::CX, cfg::CY, cfg::CAL_RIGHT_Z_IN, deg2rad(cfg::CAL_RIGHT_PITCH_DEG), cfg::CAL_RIGHT_X_IN,
                       cfg::CAL_RIGHT_Y_IN, deg2rad(cfg::CAL_RIGHT_YAW_DEG), deg2rad(cfg::CAL_RIGHT_ROLL_DEG)};
  }
  return cameraNominal(side, pitchDeg < -900.0 ? cfg::CAM_PITCH_DEG : pitchDeg, yawDeg);
}

}  // namespace trk
