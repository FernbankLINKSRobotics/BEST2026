// autocal.hpp -- AUTO-CALIBRATION of the camera from the arm markers (config.hpp "ARM MARKERS").
// The arm visits a few angles (AUTOCAL_POSES_DEG). At each one the colour-box centres are averaged. The marker
// positions come from the CAD arm geometry + the pot angle, so they are known 3D points. We solve the lens position
// (X, Y, Z) and pitch / yaw / roll that put the CAD points onto the seen boxes. The tape-measured numbers in
// config.hpp are the starting point and a soft "prior" (AUTOCAL_PRIOR_*), so a rough tape measure is enough.
// LIMIT: every marker is on the arm, so a pot LEVEL error moves all of them together -- the solver cannot tell
// that from the camera sitting a little higher / tilted. Teach the pot LEVEL with a phone level first.
// Pure C++ (no PROS).
#pragma once
#include <cmath>
#include "config.hpp"
#include "geometry.hpp"
#include "color_ref.hpp"

namespace trk {

struct CalObs { double armDeg; int k; double u, v; };   // averaged box centre of marker k at that arm angle

// Averages the matched boxes over the frames of one arm pose.
struct PoseAccum {
  double su[MAXM] = {0}, sv[MAXM] = {0}, sumDeg = 0;
  int cnt[MAXM] = {0}, frames = 0;
  void reset() { *this = PoseAccum(); }
  void add(const MarkerResult& R, double armDeg) {
    ++frames; sumDeg += armDeg;
    for (int k = 0; k < MAXM; ++k) if (R.seen[k]) { su[k] += R.u[k]; sv[k] += R.v[k]; ++cnt[k]; }
  }
  double meanDeg() const { return frames ? sumDeg / frames : 0; }
  // blocks seen in at least half the frames -> observations. Returns how many were added.
  int emit(CalObs* out, int& n, int maxN) const {
    int added = 0;
    for (int k = 0; k < MAXM; ++k)
      if (cnt[k] * 2 >= frames && cnt[k] > 0 && n < maxN) { out[n++] = {meanDeg(), k, su[k] / cnt[k], sv[k] / cnt[k]}; ++added; }
    return added;
  }
};

struct CalResult {
  bool ok = false;
  const char* why = "";
  CameraModel cam{};
  double rmsPx = 0;
  int nObs = 0;
  double d[6] = {0, 0, 0, 0, 0, 0};    // change from the prior: pitch, yaw, roll [rad], x, y, z [in]
  double sig[6] = {0, 0, 0, 0, 0, 0};  // 1-sigma of each (deg for the angles, in for the position)
};

inline CameraModel calCamera(const CameraModel& prior, const double* x) {
  CameraModel c = prior; c.useAxes = false;
  c.pitch += x[0]; c.yaw += x[1]; c.roll += x[2]; c.xoff += x[3]; c.yoff += x[4]; c.height += x[5];
  return c;
}

// prior = the measured / nominal camera (cameraNominal). solvePos = false: angles only (position = tape measure).
inline CalResult autoCalibrate(const CameraModel& prior, int side, const CalObs* obs, int n, bool solvePos = true) {
  CalResult C; C.nObs = n; C.cam = prior;
  if (n < cfg::AUTOCAL_MIN_OBS) { C.why = "too few blocks seen"; return C; }
  if (2 * n + 6 > GN_MAXR) n = (GN_MAXR - 6) / 2;
  int nm; const ArmMarker* mk = markerSet(side, nm);
  const int np = solvePos ? 6 : 3;
  const double sA = deg2rad(cfg::AUTOCAL_PRIOR_ANG_DEG), sP = cfg::AUTOCAL_PRIOR_POS_IN, sPx = cfg::AUTOCAL_SIG_PX;
  auto resid = [&](const double* x, double* r) {
    const CameraModel c = calCamera(prior, x);
    for (int i = 0; i < n; ++i) {
      if (obs[i].k < 0 || obs[i].k >= nm) return false;
      Pixel p; if (!markerPixel(c, obs[i].armDeg, mk[obs[i].k], p)) return false;
      r[2 * i] = (obs[i].u - p.u) / sPx; r[2 * i + 1] = (obs[i].v - p.v) / sPx;
    }
    for (int j = 0; j < np; ++j) r[2 * n + j] = x[j] / (j < 3 ? sA : sP);
    return true;
  };
  double x[6] = {0, 0, 0, 0, 0, 0}, cov[6][6];
  // angles first (they move the picture most), then everything
  if (solvePos && !gaussNewton(resid, 2 * n + 3, 3, x, 10)) { C.why = "no solution (angles)"; return C; }
  if (!gaussNewton(resid, 2 * n + np, np, x, 15, nullptr, cov)) { C.why = "no solution"; return C; }
  // pixel RMS without the prior terms
  double r[GN_MAXR]; resid(x, r);
  double s2 = 0; for (int i = 0; i < 2 * n; ++i) s2 += r[i] * r[i];
  C.rmsPx = std::sqrt(s2 / (2 * n)) * sPx;
  for (int j = 0; j < np; ++j) { C.d[j] = x[j]; C.sig[j] = std::sqrt(std::fabs(cov[j][j])) * (j < 3 ? 180.0 / PI : 1.0); }
  C.cam = calCamera(prior, x);
  if (C.rmsPx > cfg::AUTOCAL_MAX_RMS_PX) { C.why = "blocks do not fit (check CAM_ROLL, colours, pot LEVEL)"; return C; }
  C.ok = true; C.why = "ok";
  return C;
}

}  // namespace trk
