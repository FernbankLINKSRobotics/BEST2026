// blob_cycle_test.cpp -- laptop check of the per-decal colour sets (Dec 2026): box merging, set-only matching and
// the set swap cycle (color_ref.hpp mergeBlobs / sameSig / SetCycle).
// g++ -std=c++17 -O2 -I../include blob_cycle_test.cpp -o blob_cycle_test && ./blob_cycle_test
#include <cstdio>
#include <cmath>
#include "tracker/config.hpp"
#include "tracker/mount.hpp"
#include "tracker/color_ref.hpp"
using namespace trk;

static int fails = 0;
static void check(bool ok, const char* what) {
  std::printf("  %s  %s\n", ok ? "ok  " : "FAIL", what);
  if (!ok) ++fails;
}
static bool approx(double a, double b, double tol = 1e-6) { return std::fabs(a - b) <= tol; }

int main() {
  const int CY = cfg::COL_CYAN, MG = cfg::COL_MAGENTA;
  const int BR = cfg::PANEL_BRACE, ST = cfg::PANEL_STRIP;

  std::printf("== mergeBlobs\n");
  {  // one 20 x 32 block reported as two fragments (top 20 x 14, bottom 20 x 15, 2 px gap)
    Blob b[2] = {{CY, 100, 87, 20, 14, BR}, {CY, 100, 104.5, 20, 15, BR}};
    const int n = mergeBlobs(b, 2);
    check(n == 1, "two fragments of one block -> one box");
    check(n == 1 && approx(b[0].u, 100) && approx(b[0].v, 96) && approx(b[0].w, 20) && approx(b[0].h, 32),
          "joined box = the whole block (centre 100,96, 20 x 32)");
  }
  {  // three fragments in a row join transitively
    Blob b[3] = {{MG, 10, 10, 6, 6, BR}, {MG, 17, 10, 6, 6, BR}, {MG, 24, 10, 6, 6, BR}};
    const int n = mergeBlobs(b, 3);
    check(n == 1 && approx(b[0].u, 17) && approx(b[0].w, 20), "three fragments in a row -> one box");
  }
  {  // two real same-colour blocks 32 px apart stay separate
    Blob b[2] = {{CY, 100, 100, 20, 20, BR}, {CY, 132, 100, 20, 20, BR}};
    check(mergeBlobs(b, 2) == 2, "same-colour blocks 32 px apart stay separate");
  }
  {  // touching blocks of different colours, or the same colour from different sets, are never joined
    Blob b[2] = {{CY, 100, 100, 20, 20, BR}, {MG, 120, 100, 20, 20, BR}};
    check(mergeBlobs(b, 2) == 2, "touching different colours stay separate");
    Blob c[2] = {{CY, 100, 100, 20, 20, BR}, {CY, 110, 100, 20, 20, ST}};
    check(mergeBlobs(c, 2) == 2, "overlapping same colour from different sets stay separate");
  }
  {  // speckle dropped, a thin real edge-on block (18 x 4) kept
    Blob b[2] = {{CY, 50, 50, 3, 3, BR}, {MG, 80, 50, 18, 4, BR}};
    const int n = mergeBlobs(b, 2);
    check(n == 1 && b[0].color == MG, "3 x 3 speckle dropped, 18 x 4 edge-on block kept");
  }

  std::printf("== sameSig (a block only matches its own decal's set)\n");
  {
    ArmMarker braceCyan = cfg::MARKERS_RIGHT_CAM[0];
    check(braceCyan.panel == BR && braceCyan.color == CY, "marker 0 is the brace CYAN block");
    check(sameSig({CY, 0, 0, 1, 1, BR}, braceCyan), "brace-set CYAN box matches the brace CYAN block");
    check(!sameSig({CY, 0, 0, 1, 1, ST}, braceCyan), "strip-set CYAN box does NOT match the brace CYAN block");
    check(!sameSig({MG, 0, 0, 1, 1, BR}, braceCyan), "brace-set MAGENTA box does NOT match it");
    // in matchMarkers: a strip-set cyan box sitting exactly on the brace block's prediction is not taken
    double pu[1] = {100}, pv[1] = {100}; bool have[1] = {true}; int idx[1];
    Blob wrong[1] = {{CY, 100, 100, 20, 20, ST}};
    check(matchMarkers(wrong, 1, &braceCyan, 1, pu, pv, have, 90, 14, idx) == 0, "matchMarkers ignores the other set's box");
    Blob right[1] = {{CY, 103, 98, 20, 20, BR}};
    check(matchMarkers(right, 1, &braceCyan, 1, pu, pv, have, 90, 14, idx) == 1 && idx[0] == 0, "... and takes its own set's box");
  }

  std::printf("== SetCycle\n");
  {
    SetCycle sc;
    const int S = cfg::VIS_SWAP_SETTLE_MS;
    std::uint32_t t = 1000;
    int load = sc.reset(t);
    check(load == SetCycle::firstEnabled(), "starts with the first enabled set");
    Blob f[2] = {{CY, 50, 50, 10, 10}, {MG, 90, 50, 10, 10}};
    check(sc.onFrame(f, 2, t + S / 2) == -1 && !sc.fresh[load], "a frame inside the settle time after a swap is ignored");
    int order[cfg::VIS_N_SETS + 1], no = 0; order[no++] = load;
    bool everFullEarly = false;
    int nEnabled = 0; for (int s = 0; s < cfg::VIS_N_SETS; ++s) nEnabled += cfg::VIS_SET_ENABLED[s];
    for (int k = 0; k < nEnabled; ++k) {
      t += S + 5;
      Blob g[2] = {{CY, 50, 50, 10, 10}, {MG, 90, 50, 10, 10}};
      const int nx = sc.onFrame(g, 2, t);
      if (k < nEnabled - 1) { if (sc.full()) everFullEarly = true; if (nx >= 0 && no <= cfg::VIS_N_SETS) order[no++] = nx; }
    }
    bool inOrder = true;
    for (int i = 1; i < no; ++i) if (order[i] != sc.nextEnabled(order[i - 1])) inOrder = false;
    check(inOrder && no == nEnabled, "visits every enabled set once, in order");
    check(!everFullEarly, "no full frame before every enabled set was seen");
    check(sc.full(), "full frame once every enabled set has a fresh frame");
    Blob out[3 * SetCycle::MAXB];
    const int n = sc.take(out, 3 * SetCycle::MAXB);
    bool tagged = n == 2 * nEnabled;
    for (int i = 0; i < n; ++i) if (out[i].set < 0 || !cfg::VIS_SET_ENABLED[out[i].set]) tagged = false;
    check(tagged, "full frame = 2 boxes per set, each tagged with an enabled set");
    check(!sc.full(), "after take(), the next full frame starts empty");
  }
  {  // hold: camera_test tuning view keeps one set loaded
    SetCycle sc; sc.hold = cfg::PANEL_STRIP;
    std::uint32_t t = 0; const int load = sc.reset(t);
    check(load == cfg::PANEL_STRIP, "hold loads the held set");
    Blob g[1] = {{CY, 50, 50, 10, 10}};
    t += cfg::VIS_SWAP_SETTLE_MS + 1;
    check(sc.onFrame(g, 1, t) == -1 && sc.full(), "hold never swaps; one frame of the held set is a full frame");
    Blob out[SetCycle::MAXB];
    const int n = sc.take(out, SetCycle::MAXB);
    check(n == 1 && out[0].set == cfg::PANEL_STRIP, "held frame's box is tagged STRIP");
  }
  {  // onFrame merges the fragments it is given
    SetCycle sc; std::uint32_t t = 0; sc.reset(t, BR); t += cfg::VIS_SWAP_SETTLE_MS + 1;
    Blob g[2] = {{CY, 100, 87, 20, 14}, {CY, 100, 104.5, 20, 15}};
    sc.onFrame(g, 2, t);
    check(sc.nLast[BR] == 1 && approx(sc.last[BR][0].h, 32), "boxes are merged as they come in");
  }

  std::printf(fails ? "FAILED %d\n" : "ALL PASSED\n", fails);
  return fails;
}
