// color_ref.hpp -- ARM MARKERS: printed colour blocks on the arm's brace and on the far arm plate's inner face
// (config.hpp "ARM MARKERS"). The AI Vision Sensor reports each block as a colour box. Every block's 3D position
// comes from the CAD arm geometry + the arm pot angle, so the blocks are known 3D points that move with the arm.
// They are used two ways:
//   1) markerCheck(): match-start SELF-CHECK -- pitch / yaw / roll change since the baseline recorded right
//      after auto-calibration (errors in the measured positions mostly cancel).
//   2) autocal.hpp: AUTO-CALIBRATION -- lens position + pitch / yaw / roll from several arm angles.
// No AprilTags on the robot (hub ruling); printed paper glued on = decal; rule 1.3.2.3.B lets decal colour be
// used functionally. Pure C++ (no PROS).
#pragma once
#include <cmath>
#include <cstdint>
#include "config.hpp"
#include "geometry.hpp"

namespace trk {

// One colour box. set = the decal colour set (cfg::PANEL_*) that was loaded in the sensor when it was seen;
// -1 = untagged (matches any decal; only for old synthetic data).
struct Blob { int color; double u, v, w, h; int set = -1; };
using cfg::ArmMarker;
constexpr int MAXM = cfg::MAX_MARKERS;

// A box can be a block only if it has the block's colour AND came from the block's own decal colour set.
inline bool sameSig(const Blob& b, const ArmMarker& m) { return b.color == m.color && (b.set < 0 || b.set == m.panel); }

// ---------- box clean-up: join the fragments of one block, drop speckle ----------
// Same colour + same set boxes that overlap or whose edges are within gapPx become their union box (repeated until
// nothing changes). Then boxes under minArea px^2 are dropped. In place; returns the new count.
inline int mergeBlobs(Blob* b, int n, double gapPx = cfg::BLOB_MERGE_GAP_PX, double minArea = cfg::BLOB_MIN_AREA_PX) {
  bool joined = true;
  while (joined) {
    joined = false;
    for (int i = 0; i < n && !joined; ++i)
      for (int j = i + 1; j < n; ++j) {
        if (b[i].color != b[j].color || b[i].set != b[j].set) continue;
        const double i0 = b[i].u - 0.5 * b[i].w, i1 = b[i].u + 0.5 * b[i].w, j0 = b[j].u - 0.5 * b[j].w, j1 = b[j].u + 0.5 * b[j].w;
        const double k0 = b[i].v - 0.5 * b[i].h, k1 = b[i].v + 0.5 * b[i].h, l0 = b[j].v - 0.5 * b[j].h, l1 = b[j].v + 0.5 * b[j].h;
        const double gu = std::fmax(i0, j0) - std::fmin(i1, j1), gv = std::fmax(k0, l0) - std::fmin(k1, l1);  // <= 0: overlap
        if (gu > gapPx || gv > gapPx) continue;
        const double u0 = std::fmin(i0, j0), u1 = std::fmax(i1, j1), v0 = std::fmin(k0, l0), v1 = std::fmax(k1, l1);
        b[i].u = 0.5 * (u0 + u1); b[i].v = 0.5 * (v0 + v1); b[i].w = u1 - u0; b[i].h = v1 - v0;
        b[j] = b[--n];
        joined = true;
        break;
      }
  }
  int m = 0;
  for (int i = 0; i < n; ++i) if (b[i].w * b[i].h >= minArea) b[m++] = b[i];
  return m;
}

// ---------- colour-set cycling: 12 colours through a sensor that holds 7 ----------
// The program loads one decal's 4 colours into ids 1..4, takes one settled frame, swaps to the next enabled set, ...
// A FULL frame = the latest boxes of every enabled set (the arm is held still while these are used).
// hold >= 0 keeps that one set loaded (camera_test tuning view); a full frame is then that set alone.
struct SetCycle {
  static constexpr int MAXB = 32;                 // boxes kept per set
  int loaded = 0, hold = -1;
  std::uint32_t swapMs = 0;
  bool fresh[cfg::VIS_N_SETS] = {false};
  Blob last[cfg::VIS_N_SETS][MAXB];
  int nLast[cfg::VIS_N_SETS] = {0};

  static int firstEnabled() { for (int s = 0; s < cfg::VIS_N_SETS; ++s) if (cfg::VIS_SET_ENABLED[s]) return s; return 0; }
  int nextEnabled(int s) const {
    for (int k = 1; k <= cfg::VIS_N_SETS; ++k) { const int t = (s + k) % cfg::VIS_N_SETS; if (cfg::VIS_SET_ENABLED[t]) return t; }
    return s;
  }
  // Start over with set `first` loaded at time now. Returns the set to load.
  int reset(std::uint32_t now, int first = -1) {
    loaded = first >= 0 ? first : hold >= 0 ? hold : firstEnabled();
    swapMs = now;
    for (int s = 0; s < cfg::VIS_N_SETS; ++s) { fresh[s] = false; nLast[s] = 0; }
    return loaded;
  }
  // Call with EVERY camera read's colour boxes (their set is overwritten with `loaded`); the settle time, not a
  // "new picture" test, decides which reads count (a still scene can give identical frames). A read is used only
  // VIS_SWAP_SETTLE_MS after the last swap / used read, so used reads are always different pictures taken with the
  // current colours. Returns the set to load now, or -1 = keep the current one.
  int onFrame(Blob* b, int n, std::uint32_t now) {
    if (now - swapMs < (std::uint32_t)cfg::VIS_SWAP_SETTLE_MS) return -1;   // may still be the old colours / picture
    {                                             // drop colours switched off for this set (VIS_COLOR_ENABLED)
      int k = 0;
      for (int i = 0; i < n; ++i)
        if (b[i].color >= 1 && b[i].color <= 4 && cfg::VIS_COLOR_ENABLED[loaded][b[i].color - 1]) { b[k] = b[i]; b[k].set = loaded; ++k; }
      n = k;
    }
    n = mergeBlobs(b, n);
    nLast[loaded] = n < MAXB ? n : MAXB;
    for (int i = 0; i < nLast[loaded]; ++i) last[loaded][i] = b[i];
    fresh[loaded] = true;
    swapMs = now;
    const int next = hold >= 0 ? hold : nextEnabled(loaded);
    if (next == loaded) return -1;
    loaded = next;
    return next;
  }
  bool full() const {
    if (hold >= 0) return fresh[hold];
    for (int s = 0; s < cfg::VIS_N_SETS; ++s) if (cfg::VIS_SET_ENABLED[s] && !fresh[s]) return false;
    return true;
  }
  // Copies the full frame (all sets' latest boxes) to out and starts collecting the next one. Returns the count.
  int take(Blob* out, int maxOut) {
    int n = 0;
    for (int s = 0; s < cfg::VIS_N_SETS; ++s) {
      if (hold >= 0 ? s != hold : !cfg::VIS_SET_ENABLED[s]) continue;
      for (int i = 0; i < nLast[s] && n < maxOut; ++i) out[n++] = last[s][i];
      fresh[s] = false;
    }
    return n;
  }
};

// The self-check baseline pasted in config.hpp for a corner. Returns true if it has enough blocks to be used.
struct MarkBase { const double* u; const double* v; double deg; };
inline MarkBase markerBaseline(int side) {
  return side > 0 ? MarkBase{cfg::REF_LEFT_U, cfg::REF_LEFT_V, cfg::REF_LEFT_DEG} : MarkBase{cfg::REF_RIGHT_U, cfg::REF_RIGHT_V, cfg::REF_RIGHT_DEG};
}
inline bool haveBaseline(int side) {
  const MarkBase b = markerBaseline(side); int n = 0;
  for (int k = 0; k < cfg::MAX_MARKERS; ++k) if (b.u[k] != 0 || b.v[k] != 0) ++n;
  return n >= cfg::MARK_MIN_SOLVE;
}

inline const ArmMarker* markerSet(int side, int& n) {
  n = side > 0 ? cfg::N_MARKERS_LEFT_CAM : cfg::N_MARKERS_RIGHT_CAM;
  return side > 0 ? cfg::MARKERS_LEFT_CAM : cfg::MARKERS_RIGHT_CAM;
}

// Robot-frame point at arm coordinates (s along the arm from axle 2, t across it in the arm plane,
// + = up when level; y = robot left) for arm angle armDeg (0 = level forward, + = up).
inline void armPoint(double armDeg, double s, double t, double y, double out[3]) {
  const double a = deg2rad(armDeg), ux = std::cos(a), uz = std::sin(a), nx = -std::sin(a), nz = std::cos(a);
  out[0] = cfg::ARM_PIVOT_X_IN + s * ux + t * nx;
  out[1] = y;
  out[2] = cfg::ARM_PIVOT_Z_IN + s * uz + t * nz;
}
inline void markerPos(double armDeg, const ArmMarker& m, double out[3]) { armPoint(armDeg, m.s, m.t, m.y, out); }

// The 4 printed corners of a block (brace panel: in the s-y plane; strip / old decal: side face, s-t plane).
inline void markerCorners(double armDeg, const ArmMarker& m, double P[4][3]) {
  for (int c = 0; c < 4; ++c) {
    const double ds = (c & 1 ? 0.5 : -0.5) * m.ls, dw = (c & 2 ? 0.5 : -0.5) * m.lw;
    if (m.panel == cfg::PANEL_BRACE) armPoint(armDeg, m.s + ds, m.t, m.y + dw, P[c]);
    else armPoint(armDeg, m.s + ds, m.t + dw, m.y, P[c]);
  }
}

// Where the sensor's colour box centre should be: the centre of the box around the 4 projected corners
// (that is what the AI Vision Sensor reports; for big, slanted blocks it is not the projected centre).
// markerBox also gives the box size (w, h px): for logging a seen box against the expected one.
inline bool markerBox(const CameraModel& c, double armDeg, const ArmMarker& m, double& u, double& v, double& w, double& h) {
  double P[4][3]; markerCorners(armDeg, m, P);
  double u0 = 1e9, u1 = -1e9, v0 = 1e9, v1 = -1e9;
  for (int k = 0; k < 4; ++k) {
    Pixel q; if (!pointToPixel(c, P[k][0], P[k][1], P[k][2], q)) return false;
    u0 = std::fmin(u0, q.u); u1 = std::fmax(u1, q.u); v0 = std::fmin(v0, q.v); v1 = std::fmax(v1, q.v);
  }
  u = 0.5 * (u0 + u1); v = 0.5 * (v0 + v1); w = u1 - u0; h = v1 - v0;
  return true;
}
inline bool markerPixel(const CameraModel& c, double armDeg, const ArmMarker& m, Pixel& out) {
  double w, h; return markerBox(c, armDeg, m, out.u, out.v, w, h);
}

// Mirror a camera to the other front corner (same physical mount): used to catch a wrong CAM_SIDE.
inline CameraModel mirrorCamera(const CameraModel& c) { CameraModel m = c; m.yoff = -c.yoff; m.yaw = -c.yaw; m.useAxes = false; return m; }

// Match blocks to boxes. pu/pv = predicted pixels (have[k] = prediction exists). Step 1: try every whole-
// pattern shift that puts one predicted block on a same-colour box within alignPx; keep the shift that lines up
// the most blocks (within searchPx). Step 2: each block takes its nearest unused same-colour box within searchPx
// of (prediction + shift). idx[k] = box index or -1. Returns the number matched.
inline int matchMarkers(const Blob* b, int nb, const ArmMarker* mk, int nm, const double* pu, const double* pv,
                        const bool* have, double alignPx, double searchPx, int* idx, double* shiftU = nullptr,
                        double* shiftV = nullptr, double* meanDist = nullptr) {
  double bestU = 0, bestV = 0; int bestN = -1; double bestCost = 1e18;
  auto score = [&](double su, double sv, int& n, double& cost) {
    n = 0; cost = 0;
    for (int k = 0; k < nm; ++k) {
      if (!have[k]) continue;
      double best = searchPx;
      for (int i = 0; i < nb; ++i) {
        if (!sameSig(b[i], mk[k])) continue;
        const double d = std::hypot(b[i].u - pu[k] - su, b[i].v - pv[k] - sv);
        if (d < best) best = d;
      }
      if (best < searchPx) { ++n; cost += best; }
    }
  };
  { int n; double cost; score(0, 0, n, cost); bestN = n; bestCost = cost + 1e-6; }   // no shift first
  for (int k = 0; k < nm; ++k) {
    if (!have[k]) continue;
    for (int i = 0; i < nb; ++i) {
      if (!sameSig(b[i], mk[k])) continue;
      const double su = b[i].u - pu[k], sv = b[i].v - pv[k];
      if (std::hypot(su, sv) > alignPx) continue;
      int n; double cost; score(su, sv, n, cost);
      if (n > bestN || (n == bestN && cost < bestCost)) { bestN = n; bestCost = cost; bestU = su; bestV = sv; }
    }
  }
  bool used[64] = {false};
  for (int k = 0; k < nm; ++k) idx[k] = -1;
  int n = 0; double sumD = 0;
  for (int pass = 0; pass < nm; ++pass) {          // greedy: globally nearest pair first
    int bk = -1, bi = -1; double bd = searchPx;
    for (int k = 0; k < nm; ++k) {
      if (!have[k] || idx[k] >= 0) continue;
      for (int i = 0; i < nb && i < 64; ++i) {
        if (used[i] || !sameSig(b[i], mk[k])) continue;
        const double d = std::hypot(b[i].u - pu[k] - bestU, b[i].v - pv[k] - bestV);
        if (d < bd) { bd = d; bk = k; bi = i; }
      }
    }
    if (bk < 0) break;
    idx[bk] = bi; used[bi] = true; ++n; sumD += bd;
  }
  if (meanDist) *meanDist = n ? sumD / n : 1e9;
  if (shiftU) *shiftU = bestU;
  if (shiftV) *shiftV = bestV;
  return n;
}

// ---------- small dense Gauss-Newton (numeric slopes), shared with autocal.hpp ----------
// resid(x, r) fills m residuals, returns false if the model breaks. np <= 6, m <= 160. x MUST have 6 entries
// (only the first np are solved; the rest are passed through unchanged).
// Returns false if the normal equations are singular. cov (optional, np*np) = inverse of J'J.
constexpr int GN_MAXR = 160;
inline bool solveLinear(double A[6][6], double* bvec, int n, double* x, double inv[6][6] = nullptr) {
  double M[6][13];
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) { M[i][j] = A[i][j]; M[i][n + 1 + j] = (i == j); }
    M[i][n] = bvec[i];
  }
  for (int c = 0; c < n; ++c) {
    int p = c;
    for (int r = c + 1; r < n; ++r) if (std::fabs(M[r][c]) > std::fabs(M[p][c])) p = r;
    if (std::fabs(M[p][c]) < 1e-14) return false;
    if (p != c) for (int j = 0; j < 2 * n + 1; ++j) { const double t = M[c][j]; M[c][j] = M[p][j]; M[p][j] = t; }
    for (int r = 0; r < n; ++r) {
      if (r == c) continue;
      const double f = M[r][c] / M[c][c];
      for (int j = 0; j < 2 * n + 1; ++j) M[r][j] -= f * M[c][j];
    }
  }
  for (int i = 0; i < n; ++i) {
    x[i] = M[i][n] / M[i][i];
    if (inv) for (int j = 0; j < n; ++j) inv[i][j] = M[i][n + 1 + j] / M[i][i];
  }
  return true;
}

template <class F>
inline bool gaussNewton(F resid, int m, int np, double* x, int iters, double* rms = nullptr, double cov[6][6] = nullptr) {
  if (m > GN_MAXR || np > 6 || m < np) return false;
  double r[GN_MAXR], rp[GN_MAXR];
  static double J[GN_MAXR][6];
  double A[6][6], g[6], step[6];
  auto build = [&]() {
    if (!resid(x, r)) return false;
    for (int k = 0; k < np; ++k) {
      double xp[6]; for (int j = 0; j < 6; ++j) xp[j] = x[j];   // x always has 6 entries
      const double h = 1e-5; xp[k] += h;
      if (!resid(xp, rp)) return false;
      for (int i = 0; i < m; ++i) J[i][k] = (rp[i] - r[i]) / h;
    }
    for (int a = 0; a < np; ++a) {
      g[a] = 0; for (int i = 0; i < m; ++i) g[a] -= J[i][a] * r[i];
      for (int c = 0; c < np; ++c) { A[a][c] = 0; for (int i = 0; i < m; ++i) A[a][c] += J[i][a] * J[i][c]; }
    }
    return true;
  };
  for (int it = 0; it < iters; ++it) {
    if (!build() || !solveLinear(A, g, np, step)) return false;
    double mx = 0; for (int k = 0; k < np; ++k) { x[k] += step[k]; mx = std::fmax(mx, std::fabs(step[k])); }
    if (mx < 1e-10) break;
  }
  if (cov && (!build() || !solveLinear(A, g, np, step, cov))) return false;
  if (rms) {
    if (!resid(x, r)) return false;
    double s2 = 0; for (int i = 0; i < m; ++i) s2 += r[i] * r[i];
    *rms = std::sqrt(s2 / m);
  }
  return true;
}

inline CameraModel applyEuler(const CameraModel& cam0, const double d[3]) {
  CameraModel c = cam0; c.pitch += d[0]; c.yaw += d[1]; c.roll += d[2]; return c;
}

// ---------- predictions for one look ----------
// haveBase: expected = baseline pixel + (model now) - (model at the baseline arm angle), so CAD / tape errors
// cancel. Without a baseline (or for a block the baseline never saw): the model alone.
inline void predictMarkers(const CameraModel& cam, const ArmMarker* mk, int nm, double armDeg, bool haveBase,
                           const double* refU, const double* refV, double refDeg, double* pu, double* pv, bool* have,
                           bool needBase = false) {
  for (int k = 0; k < nm; ++k) {
    Pixel a, b; have[k] = false;
    if (!markerPixel(cam, armDeg, mk[k], a)) continue;
    const bool base = haveBase && (refU[k] != 0 || refV[k] != 0);
    if (needBase && !base) continue;
    if (base) {
      if (!markerPixel(cam, refDeg, mk[k], b)) continue;
      pu[k] = refU[k] + a.u - b.u; pv[k] = refV[k] + a.v - b.v;
    } else { pu[k] = a.u; pv[k] = a.v; }
    have[k] = inImage({pu[k], pv[k]}, cfg::IMG_W, cfg::IMG_H, -20.0);
  }
}

// ---------- one complete self-check look (robot, camera test, simulator and tests all call this) ----------
struct MarkerResult {
  int n = 0;                // blocks matched
  int nOther = 0;           // blocks the mirrored (other-corner) model would match
  bool sideWarn = false;    // the picture fits the OTHER corner better: CAM_SIDE wrong in config
  bool ok = false;          // d[] is valid
  double d[3] = {0, 0, 0};  // d_pitch, d_yaw, d_roll [rad]
  double rmsPx = 0, shiftU = 0, shiftV = 0;
  bool seen[MAXM] = {false};
  double u[MAXM] = {0}, v[MAXM] = {0};    // matched box centres
  double pu[MAXM] = {0}, pv[MAXM] = {0};  // where they were expected
};

// cam0 = the camera model the baseline was recorded with. haveBase = false: predict from the model only
// (first look) and do not solve. searchPx: per-block match radius after the shift search.
inline MarkerResult markerCheck(const CameraModel& cam0, int side, const Blob* blobs, int nb, double armDeg,
                                bool haveBase, const double* refU, const double* refV, double refDeg,
                                double searchPx = cfg::REF_SEARCH_PX, int nParams = cfg::DECAL_SOLVE_ROLL ? 3 : 2,
                                double alignPx = cfg::ALIGN_SEARCH_PX) {
  MarkerResult R;
  int nm; const ArmMarker* mk = markerSet(side, nm);
  bool have[MAXM];
  predictMarkers(cam0, mk, nm, armDeg, haveBase, refU, refV, refDeg, R.pu, R.pv, have, haveBase);
  int idx[MAXM]; double dOwn = 1e9, dOther = 1e9;
  R.n = matchMarkers(blobs, nb, mk, nm, R.pu, R.pv, have, alignPx, searchPx, idx, &R.shiftU, &R.shiftV, &dOwn);
  for (int k = 0; k < nm; ++k) if (idx[k] >= 0) { R.seen[k] = true; R.u[k] = blobs[idx[k]].u; R.v[k] = blobs[idx[k]].v; }
  {  // other corner: mirrored camera + that corner's marker set, model only
    int no; const ArmMarker* mo = markerSet(-side, no);
    const CameraModel cm = mirrorCamera(cam0);
    double ou[MAXM], ov[MAXM]; bool oh[MAXM]; int oi[MAXM];
    predictMarkers(cm, mo, no, armDeg, false, refU, refV, refDeg, ou, ov, oh);
    R.nOther = matchMarkers(blobs, nb, mo, no, ou, ov, oh, alignPx, searchPx, oi, nullptr, nullptr, &dOther);
    // the other corner explains the picture clearly better: more blocks, or as many and a much tighter fit
    R.sideWarn = R.nOther >= 3 && (R.nOther >= R.n + 2 || (R.nOther >= R.n && 2.0 * dOther + 1.0 < dOwn));
  }
  if (!haveBase || R.sideWarn || R.n < cfg::MARK_MIN_SOLVE) return R;
  // expected(d) = ref + model(cam0 + d, now) - model(cam0, ref)
  double base[MAXM][2]; int use[MAXM], m = 0;
  for (int k = 0; k < nm; ++k) {
    if (!R.seen[k]) continue;
    Pixel b; if (!markerPixel(cam0, refDeg, mk[k], b)) continue;
    base[m][0] = refU[k] - b.u; base[m][1] = refV[k] - b.v; use[m++] = k;
  }
  if (m < cfg::MARK_MIN_SOLVE) return R;
  auto resid = [&](const double* x, double* r) {
    const double dd[3] = {x[0], x[1], nParams > 2 ? x[2] : 0.0};
    const CameraModel c = applyEuler(cam0, dd);
    for (int i = 0; i < m; ++i) {
      Pixel a; if (!markerPixel(c, armDeg, mk[use[i]], a)) return false;
      r[2 * i] = R.u[use[i]] - (a.u + base[i][0]);
      r[2 * i + 1] = R.v[use[i]] - (a.v + base[i][1]);
    }
    return true;
  };
  double x[6] = {0, 0, 0, 0, 0, 0};
  if (!gaussNewton(resid, 2 * m, nParams, x, 6, &R.rmsPx)) return R;
  R.d[0] = x[0]; R.d[1] = x[1]; R.d[2] = nParams > 2 ? x[2] : 0.0;
  R.ok = rad2deg(std::fabs(R.d[0])) <= cfg::REF_MAX_DEG && rad2deg(std::fabs(R.d[1])) <= cfg::REF_MAX_DEG &&
         rad2deg(std::fabs(R.d[2])) <= cfg::REF_MAX_DEG && R.rmsPx <= cfg::REF_MAX_RMS_PX;
  return R;
}

}  // namespace trk
