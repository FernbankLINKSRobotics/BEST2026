// marker_test.cpp -- laptop check of the ARM MARKERS: auto-calibration + match-start self-check, BOTH camera corners.
// g++ -std=c++17 -O2 -I../include marker_test.cpp -o marker_test && ./marker_test [px noise per box edge] [1 = old decals unseen]
// Boxes are simulated the way the AI Vision Sensor reports them: an integer box around the projected block
// corners, each edge jittered. Blocks hidden in the CAD study (tools/cad_view_study.py) are dropped:
// the brace's two axle-2-end blocks below arm -5 deg. A stray orange box (plywood?) is added to every frame.
#include <cstdio>
#include <cmath>
#include <random>
#include <cstdlib>
#include <algorithm>
#include <vector>
#include "tracker/config.hpp"
#include "tracker/mount.hpp"
#include "tracker/color_ref.hpp"
#include "tracker/autocal.hpp"
using namespace trk;
static double SIG = 0.7;
static bool DROP_OLD = false;   // argv[2] = 1: the sensor never reports the thin old-decal boxes
static std::mt19937 rng(7);

static bool hiddenInCad(const ArmMarker& m, double armDeg) {
  if (DROP_OLD && m.panel == cfg::PANEL_OLD_DECAL) return true;
  if (armDeg > 15.0 && m.panel == cfg::PANEL_STRIP && std::fabs(m.s - 8.8) > 0.1) return true;   // CAD study at +20
  if (armDeg > 15.0 && m.panel == cfg::PANEL_OLD_DECAL && m.t < 0 && m.s > cfg::OLD_DECAL_ALONG_IN) return true;
  return m.panel == cfg::PANEL_BRACE && m.s < cfg::BR_S && armDeg < -5.0;
}
// 'truth' camera on corner 'trueSide' looks at the arm (true angle armDeg) -> colour boxes
static int makeBlobs(const CameraModel& truth, int trueSide, double armDeg, double sig, Blob* out, bool stray = true) {
  std::normal_distribution<double> N(0, 1);
  int nm; const ArmMarker* mk = markerSet(trueSide, nm);
  int n = 0;
  for (int k = 0; k < nm; ++k) {
    if (hiddenInCad(mk[k], armDeg)) continue;
    double P[4][3]; markerCorners(armDeg, mk[k], P);
    double u0 = 1e9, u1 = -1e9, v0 = 1e9, v1 = -1e9; bool ok = true;
    for (int c = 0; c < 4; ++c) {
      Pixel q; if (!pointToPixel(truth, P[c][0], P[c][1], P[c][2], q)) { ok = false; break; }
      u0 = std::min(u0, q.u); u1 = std::max(u1, q.u); v0 = std::min(v0, q.v); v1 = std::max(v1, q.v);
    }
    if (!ok || u0 < 1 || v0 < 1 || u1 > 319 || v1 > 239) continue;
    const double x0 = std::round(u0 + sig * N(rng)), x1 = std::round(u1 + sig * N(rng));
    const double y0 = std::round(v0 + sig * N(rng)), y1 = std::round(v1 + sig * N(rng));
    out[n++] = {mk[k].color, 0.5 * (x0 + x1), 0.5 * (y0 + y1), x1 - x0, y1 - y0, mk[k].panel};   // seen with its decal's set
  }
  if (stray) out[n++] = {cfg::COL_ORANGE, 150.0 + 60 * N(rng), 120.0 + 40 * N(rng), 8, 6, cfg::PANEL_BRACE};
  return n;
}
static double tableErr(const CameraModel& truth, const CameraModel& model, double x = 24, double y = 0) {
  Pixel px; if (!pointToPixel(truth, x, y, cfg::TABLE_TAG_Z_IN, px)) return 99;
  Vec2 a; if (!pixelToPlaneZ(model, px, cfg::TABLE_TAG_Z_IN, a)) return 99;
  return std::hypot(a.x - x, a.y - y);
}
// the robot's sweep: every pose, AUTOCAL_FRAMES frames, matched against the PRIOR model (no baseline)
static int sweep(const CameraModel& prior, const CameraModel& truth, int side, double potErrDeg, CalObs* obs,
                 PoseAccum* checkPose) {
  int n = 0;
  for (double pose : cfg::AUTOCAL_POSES_DEG) {
    PoseAccum acc;
    for (int f = 0; f < cfg::AUTOCAL_FRAMES; ++f) {
      std::normal_distribution<double> N(0, 1);
      const double armTrue = pose + 0.2 * N(rng);
      Blob b[16]; const int nb = makeBlobs(truth, side, armTrue, SIG, b);
      const double armRead = armTrue + potErrDeg;
      MarkerResult R = markerCheck(prior, side, b, nb, armRead, false, nullptr, nullptr, 0, 20.0);
      acc.add(R, armRead);
    }
    acc.emit(obs, n, 72);
    if (std::fabs(pose - cfg::ARM_CAMCHECK_DEG) < 0.01 && checkPose) *checkPose = acc;
  }
  return n;
}

static int runSide(int side) {
  int fails = 0;
  const CameraModel prior = cameraNominal(side);
  std::printf("camera (tape measure): %s corner, lens X %.2f Y %+.2f Z %.2f, pitch %.1f yaw %+.1f roll %.0f | box-edge noise %.1f px%s\n",
              side > 0 ? "LEFT" : "RIGHT", prior.xoff, prior.yoff, prior.height, rad2deg(prior.pitch), rad2deg(prior.yaw),
              rad2deg(prior.roll), SIG, DROP_OLD ? " | old decals NOT reported" : "");
  // 1) what the camera sees vs arm angle
  {
    int nm; markerSet(side, nm);
    for (int a = -20; a <= 20; a += 10) {
      Blob b[16]; const int nb = makeBlobs(prior, side, a, 0, b, false);
      std::printf("   arm %+3d: %d/%d blocks in the picture", a, nb, nm);
      if (a == 0) {
        std::printf("  (box sizes:");
        for (int i = 0; i < nb; ++i) std::printf(" %.0fx%.0f", b[i].w, b[i].h);
        std::printf(")");
        if (nb != nm && !DROP_OLD) ++fails;
      }
      std::printf("\n");
    }
  }
  {
    int nmAll; markerSet(side, nmAll);
    std::printf("   blocks in the picture at CHECK vs the REAL aim (rows pitch down, cols yaw inward):\n         ");
    for (int y = 10; y <= 40; y += 5) std::printf(" yaw%2d", y);
    std::printf("\n");
    for (int p = 40; p <= 58; p += 3) {
      std::printf("   p%2d  ", p);
      for (int y = 10; y <= 40; y += 5) {
        CameraModel t = cameraNominal(side, p, -side * y); Blob b[16];
        std::printf("  %2d/%d", makeBlobs(t, side, cfg::ARM_CAMCHECK_DEG, 0, b, false), nmAll);
      }
      std::printf("\n");
    }
  }
  // 2) AUTO-CALIBRATION: the real camera differs from the tape measure
  struct Case { const char* name; double dp, dy, dr, dx, dyy, dz, potErr; };
  const Case cases[] = {
      {"tape measure exact            ", 0, 0, 0, 0, 0, 0, 0},
      {"pos off 1.0/0.8/0.6 in, P+3 Y+6", 3, 6, 2, 1.0, -0.8, 0.6, 0},
      {"yaw really 30 in (config 20)  ", -2, 10, -3, -0.5, 0.5, -0.4, 0},
      {"pos off 1.5 in, Y+8, R-4      ", 1.5, 8, -4, -1.5, 1.0, 1.0, 0},
      {"as case 2 + pot LEVEL 1 deg off", 3, 6, 2, 1.0, -0.8, 0.6, 1.0},
      {"yaw really 12 in (fewer blocks)", 0, -8, 0, 0, 0, 0, 0},
  };
  CameraModel calCam = prior; PoseAccum checkAcc; bool haveCal = false;
  std::printf("== AUTO-CALIBRATION (poses");
  for (double p : cfg::AUTOCAL_POSES_DEG) std::printf(" %+.0f", p);
  std::printf(", %d frames each)\n", cfg::AUTOCAL_FRAMES);
  for (int ci = 0; ci < (int)(sizeof cases / sizeof cases[0]); ++ci) {
    const Case& c = cases[ci];
    CameraModel truth = prior;
    truth.pitch += deg2rad(c.dp); truth.yaw += deg2rad(c.dy) * -side;   // + = more INWARD on either corner truth.roll += deg2rad(c.dr);
    truth.xoff += c.dx; truth.yoff += c.dyy; truth.height += c.dz;
    CalObs obs[72]; PoseAccum chk;
    const int n = sweep(prior, truth, side, c.potErr, obs, &chk);
    const CalResult C = autoCalibrate(prior, side, obs, n);
    const double e0 = std::max(tableErr(truth, prior), tableErr(truth, prior, 30, -8));
    const double e1 = std::max(tableErr(truth, C.cam), tableErr(truth, C.cam, 30, -8));
    std::printf("   %s: %2d sightings %s rms %.2f px | err P %+5.2f Y %+5.2f R %+5.2f deg, X %+5.2f Y %+5.2f Z %+5.2f in"
                " | table pt error %.2f -> %.2f in\n",
                c.name, n, C.ok ? "OK " : "BAD", C.rmsPx, rad2deg(C.cam.pitch - truth.pitch), rad2deg(C.cam.yaw - truth.yaw),
                rad2deg(C.cam.roll - truth.roll), C.cam.xoff - truth.xoff, C.cam.yoff - truth.yoff, C.cam.height - truth.height,
                e0, e1);
    if (ci == 1) std::printf("      solver 1-sigma: P %.2f Y %.2f R %.2f deg, X %.2f Y %.2f Z %.2f in\n",
                             C.sig[0], C.sig[1], C.sig[2], C.sig[3], C.sig[4], C.sig[5]);
    if (c.potErr == 0 && c.dy > -7 && (!C.ok || e1 > 0.3)) ++fails;
    if (!C.ok) std::printf("      -> %s\n", C.why);
    if (ci == 1) { calCam = C.cam; checkAcc = chk; haveCal = C.ok; truth.useAxes = false; }
  }
  if (!haveCal) { std::printf("FAILED: no calibration\n"); return 1; }
  // truth for the self-check = case 2's real camera
  CameraModel truth = prior;
  truth.pitch += deg2rad(3); truth.yaw += deg2rad(6) * -side; truth.roll += deg2rad(2); truth.xoff += 1.0; truth.yoff -= 0.8; truth.height += 0.6;
  // 3) baseline = the averaged boxes at the CHECK pose of that sweep
  double refU[MAXM] = {0}, refV[MAXM] = {0};
  int nRef = 0;
  for (int k = 0; k < MAXM; ++k)
    if (checkAcc.cnt[k] * 2 >= checkAcc.frames && checkAcc.cnt[k] > 0) { refU[k] = checkAcc.su[k] / checkAcc.cnt[k]; refV[k] = checkAcc.sv[k] / checkAcc.cnt[k]; ++nRef; }
  const double refDeg = checkAcc.meanDeg();
  std::printf("== SELF-CHECK (baseline: %d blocks at arm %.1f, %d frames per check)\n", nRef, refDeg, cfg::CAMCHECK_FRAMES);
  const double bumps[][3] = {{0, 0, 0}, {2, 0, 0}, {0, -3, 0}, {2, -3, 1.5}, {-1.5, 4, -1}};
  for (auto& bc : bumps) {
    CameraModel t2 = truth; t2.pitch += deg2rad(bc[0]); t2.yaw += deg2rad(bc[1]); t2.roll += deg2rad(bc[2]);
    double acc[3] = {0, 0, 0}; int good = 0, nSeen = 0;
    for (int f = 0; f < cfg::CAMCHECK_FRAMES; ++f) {
      std::normal_distribution<double> N(0, 1);
      Blob b[16]; const int nb = makeBlobs(t2, side, cfg::ARM_CAMCHECK_DEG + 0.3 * N(rng), SIG, b);
      MarkerResult R = markerCheck(calCam, side, b, nb, cfg::ARM_CAMCHECK_DEG, true, refU, refV, refDeg);
      nSeen = R.n;
      if (R.ok) { for (int j = 0; j < 3; ++j) acc[j] += R.d[j]; ++good; }
    }
    if (!good) { std::printf("   bump %+4.1f %+4.1f %+4.1f: NO SOLUTION\n", bc[0], bc[1], bc[2]); ++fails; continue; }
    for (double& a : acc) a /= good;
    const CameraModel fixed = applyEuler(calCam, acc);
    const double eB = std::max(tableErr(t2, calCam), tableErr(t2, calCam, 30, -8));
    const double eA = std::max(tableErr(t2, fixed), tableErr(t2, fixed, 30, -8));
    std::printf("   bump dP %+4.1f dY %+4.1f dR %+4.1f -> found %+5.2f %+5.2f %+5.2f (%d/%d blocks, %d fr) | table pt %.2f -> %.2f in\n",
                bc[0], bc[1], bc[2], rad2deg(acc[0]), rad2deg(acc[1]), rad2deg(acc[2]), nSeen, MAXM, good, eB, eA);
    if (eA > 0.4) ++fails;
  }
  // 4) camera physically on the OTHER corner but config says this one
  {
    const CameraModel other = mirrorCamera(truth);
    Blob b[16]; const int nb = makeBlobs(other, -side, cfg::ARM_CAMCHECK_DEG, SIG, b);
    MarkerResult R = markerCheck(prior, side, b, nb, cfg::ARM_CAMCHECK_DEG, false, nullptr, nullptr, 0, 20.0);
    std::printf("== camera really on the other corner: %d blocks fit this corner, %d fit the other -> sideWarn=%d\n",
                R.n, R.nOther, (int)R.sideWarn);
    if (!R.sideWarn) ++fails;
    MarkerResult R2 = markerCheck(prior, side, b, 0, cfg::ARM_CAMCHECK_DEG, false, nullptr, nullptr, 0, 20.0);
    Blob bo[16]; const int no = makeBlobs(truth, side, cfg::ARM_CAMCHECK_DEG, SIG, bo);
    MarkerResult R3 = markerCheck(prior, side, bo, no, cfg::ARM_CAMCHECK_DEG, false, nullptr, nullptr, 0, 20.0);
    std::printf("   correct corner: %d fit this corner, %d the other -> sideWarn=%d (no boxes: %d)\n", R3.n, R3.nOther,
                (int)R3.sideWarn, R2.n);
    if (R3.sideWarn) ++fails;
  }
  // 5) the known limit: a pot error looks like a pitch change
  {
    double acc[3] = {0, 0, 0}; int good = 0;
    for (int f = 0; f < cfg::CAMCHECK_FRAMES; ++f) {
      Blob b[16]; const int nb = makeBlobs(truth, side, cfg::ARM_CAMCHECK_DEG - 1.0, SIG, b);   // arm really 1 deg lower
      MarkerResult R = markerCheck(calCam, side, b, nb, cfg::ARM_CAMCHECK_DEG, true, refU, refV, refDeg);
      if (R.ok) { for (int j = 0; j < 3; ++j) acc[j] += R.d[j]; ++good; }
    }
    if (good) for (double& a : acc) a /= good;
    std::printf("== pot reads 1.0 deg high (camera untouched) -> self-check reports dPitch %+5.2f dYaw %+5.2f dRoll %+5.2f deg"
                " (table pt error %.2f in)\n", rad2deg(acc[0]), rad2deg(acc[1]), rad2deg(acc[2]),
                std::max(tableErr(truth, applyEuler(calCam, acc)), tableErr(truth, applyEuler(calCam, acc), 30, -8)));
  }
  std::printf(fails ? "-> %s corner: FAILED %d\n\n" : "-> %s corner: passed\n\n", side > 0 ? "LEFT" : "RIGHT", fails);
  return fails;
}

int main(int argc, char** argv) {
  if (argc > 1) SIG = std::atof(argv[1]);
  if (argc > 2) DROP_OLD = std::atoi(argv[2]) != 0;
  const int fails = runSide(-1) + runSide(+1);   // the camera moves corners with the quadrant: test both
  std::printf(fails ? "FAILED %d\n" : "ALL PASSED\n", fails);
  return fails;
}
