// arm_control.hpp -- potentiometer angles + position control for the arm (axle 2) and the
// FlapJack (axle 3). Pure C++ (no PROS) so it can be tested on a laptop.
//
// KIT POTENTIOMETER (Consumable Kit): rotary, LINEAR, 16 kOhm, panel mount, ~6 mm shaft, read 0..4095.
//   Raw -> degrees comes from MEASURED tables in config.hpp (pot_test, Nov 28 2026), not a nominal formula.
//
// Angles (degrees):
//   ARM      0 = arm pointing straight FORWARD and level, +90 = straight up,
//            more than 90 = folded back over the robot (the 24 in start cube), negative = down.
//   FLAPJACK "ground angle": 0 = fork LEVEL with the floor, + = tip raised. On this robot the FlapJack pot reads the
//            ground angle directly (plus a small arm-dependent shift, FJ_SHIFT_*); FJ_POT_RELATIVE_TO_ARM = true is the
//            old "pot rides on the arm" option.
#pragma once
#include <cmath>
#include "config.hpp"

namespace arm {

// A raw value pinned at the very end almost always means an unplugged or broken pot.
inline bool potOk(int raw, int lo = cfg::POT_FAULT_LO, int hi = cfg::POT_FAULT_HI) { return raw >= lo && raw <= hi; }

// Pot pinned at an end (+1 = top end 4095, -1 = bottom end 10, 0 = no): the reading has stopped tracking the angle.
inline int potAtEnd(int raw) {
  if (raw >= cfg::POT_RAW_MAX - cfg::POT_END_COUNTS) return +1;
  if (raw <= cfg::POT_RAW_MIN + cfg::POT_END_COUNTS) return -1;
  return 0;
}
// Never drive further into a pinned end. rawRisesWithAngle: does the raw value go UP when the joint's angle goes up?
// (ARM: no -- raising the arm lowers the raw value. FLAPJACK: yes.) mv > 0 is assumed to raise the angle (the
// controller's own convention; a backwards motor is caught by the runaway check).
inline int blockPinnedEnd(int mv, int raw, bool rawRisesWithAngle) {
  const int end = potAtEnd(raw);
  if (end == 0) return mv;
  const int angleEnd = rawRisesWithAngle ? end : -end;   // +1 = pinned at the joint's TOP angle
  if (angleEnd > 0 && mv > 0) return 0;
  if (angleEnd < 0 && mv < 0) return 0;
  return mv;
}

inline double armDegFromRaw(double raw) { return cfg::armRawToDeg(raw); }
inline double fjPotDegFromRaw(double raw) { return cfg::fjRawToPotDeg(raw); }
// FlapJack: the counts the same fork angle reads EXTRA at this arm angle (FJ_SHIFT_*, blended by arm angle).
inline double fjShiftCounts(double armDeg) {
  double a[cfg::FJ_SHIFT_N];
  for (int i = 0; i < cfg::FJ_SHIFT_N; ++i) a[i] = armDegFromRaw(cfg::FJ_SHIFT_ARM_RAW[i] + cfg::ARM_RAW_SHIFT);  // descending
  if (armDeg >= a[0]) return cfg::FJ_SHIFT_COUNTS[0];
  for (int i = 0; i + 1 < cfg::FJ_SHIFT_N; ++i)
    if (armDeg >= a[i + 1]) {
      const double f = (armDeg - a[i]) / (a[i + 1] - a[i]);
      return cfg::FJ_SHIFT_COUNTS[i] + f * (cfg::FJ_SHIFT_COUNTS[i + 1] - cfg::FJ_SHIFT_COUNTS[i]);
    }
  return cfg::FJ_SHIFT_COUNTS[cfg::FJ_SHIFT_N - 1];
}
// FlapJack raw reading + arm angle -> fork angle to the ground.
inline double fjGroundFromRaw(double raw, double armDeg) {
  if (cfg::FJ_POT_RELATIVE_TO_ARM) return fjPotDegFromRaw(raw) + armDeg;
  return fjPotDegFromRaw(raw - fjShiftCounts(armDeg));
}
// Allowed fork GROUND angles at this arm angle: the measured stops (FJ_LIM_*), blended by arm angle, minus the
// margin, also kept inside the pot guard band and FJ_MIN/MAX_DEG.
inline void fjGroundLimits(double armDeg, double& lo, double& hi) {
  constexpr int N = cfg::FJ_LIM_N;
  double a[N], l[N], h[N];
  for (int i = 0; i < N; ++i) {          // arm angles run from full back (largest) to bottom (smallest)
    a[i] = armDegFromRaw(cfg::FJ_LIM_ARM_RAW[i] + cfg::ARM_RAW_SHIFT);
    l[i] = fjGroundFromRaw(cfg::FJ_LIM_LO_RAW[i] + cfg::FJ_RAW_SHIFT, a[i]);
    h[i] = fjGroundFromRaw(cfg::FJ_LIM_HI_RAW[i] + cfg::FJ_RAW_SHIFT, a[i]);
    // Hot_Fix_v4: a stop that is only the POT'S END keeps the small FJ_POT_END_MARGIN_DEG; a real stop (H-plate,
    // brace, H-bar, floor) keeps the full FJ_LIMIT_MARGIN_DEG.
    l[i] += (cfg::FJ_LIM_LO_RAW[i] <= cfg::FJ_RAW_GUARD_LO) ? cfg::FJ_POT_END_MARGIN_DEG : cfg::FJ_LIMIT_MARGIN_DEG;
    h[i] -= (cfg::FJ_LIM_HI_RAW[i] >= cfg::FJ_RAW_GUARD_HI) ? cfg::FJ_POT_END_MARGIN_DEG : cfg::FJ_LIMIT_MARGIN_DEG;
  }
  auto blend = [&](const double* v) {
    if (armDeg >= a[0]) return v[0];
    for (int i = 0; i + 1 < N; ++i)
      if (armDeg >= a[i + 1]) { const double f = (armDeg - a[i]) / (a[i + 1] - a[i]); return v[i] + f * (v[i + 1] - v[i]); }
    return v[N - 1];
  };
  lo = blend(l);                         // margins already applied per stop above
  hi = blend(h);
  lo = std::fmax(lo, fjGroundFromRaw(cfg::FJ_RAW_GUARD_LO, armDeg));
  hi = std::fmin(hi, fjGroundFromRaw(cfg::FJ_RAW_GUARD_HI, armDeg));
  lo = std::fmax(lo, cfg::FJ_MIN_DEG);
  hi = std::fmin(hi, cfg::FJ_MAX_DEG);
  if (lo > hi) lo = hi = 0.5 * (lo + hi);
}

// Position controller for one joint driven by an MC55: P + D + gravity feed-forward.
struct Joint {
  double kp;        // mV per degree of error
  double kd;        // mV per (degree / second)
  double kg;        // mV to hold the joint against gravity when level (scaled by cos(angle))
  int    maxMv;     // output limit
  double minDeg, maxDeg;   // soft limits for the TARGET
  double tolDeg;    // "arrived" tolerance

  double target = 0;
  double lastErr = 0;
  bool   haveLast = false;
  bool   faulted = false;    // runaway detected: output stays 0 until reset()
  double growTime = 0;

  void setTarget(double t) { target = std::fmin(maxDeg, std::fmax(minDeg, t)); }
  bool atTarget(double angle) const { return std::fabs(target - angle) <= tolDeg; }

  // angle = current joint angle, gravAngleDeg = angle that sets the gravity load (0 = level)
  int output(double angle, double dt, double gravAngleDeg) {
    const double err = target - angle;
    const double dErr = haveLast && dt > 0 ? (err - lastErr) / dt : 0.0;
    // RUNAWAY CHECK: pushing hard but the error keeps GROWING for 0.4 s means the motor and the
    // pot disagree about direction (wrong SIGN or motor polarity) -- stop instead of crashing.
    if (haveLast && std::fabs(err) > 15.0 && std::fabs(err) > std::fabs(lastErr)) growTime += dt; else growTime = 0;
    if (growTime > 0.4) faulted = true;
    lastErr = err; haveLast = true;
    if (faulted) return 0;
    double mv = kp * err + kd * dErr + kg * std::cos(gravAngleDeg * 3.14159265358979 / 180.0);
    if (mv > maxMv) mv = maxMv;
    if (mv < -maxMv) mv = -maxMv;
    return static_cast<int>(mv);
  }
  void reset() { haveLast = false; faulted = false; growTime = 0; }
};

} // namespace arm
