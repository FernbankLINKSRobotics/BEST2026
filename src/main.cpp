// camera_test -- LINKS 701 AI Vision Sensor bench test: ARM-MARKER AUTO-CALIBRATION + self-check (PROS 4).
// Markers (config.hpp "ARM MARKERS", print LINKS_arm_markers_letter.pdf): the old forearm decals + a 4-block panel on the TOP of the arm
// brace + a 4-block strip on the INNER face of the far arm plate (LEFT plate for the RIGHT-corner camera).
// No AprilTags on the robot (hub); glued paper = decal; colour used functionally (rule 1.3.2.3.B).
// Build: `pros c new camera_test`, replace src/main.cpp, copy the MAIN robot's include/tracker/ into include/
// (same config.hpp numbers), `pros mu`, `pros terminal`.
//
// CONTROLS (this test program only -- the match program uses the controls-group sheet)
//   A     : AUTO-CALIBRATION. Robot still, nothing near the arm. The arm visits AUTOCAL_POSES_DEG (each from
//           above), averages AUTOCAL_FRAMES frames per pose, solves lens X/Y/Z + pitch/yaw/roll, records the
//           self-check BASELINE at the CHECK pose, and prints the lines to paste into config.hpp (~12 s).
//           The lines are named for THIS corner (CAL_RIGHT_* / REF_RIGHT_* or CAL_LEFT_* / REF_LEFT_*): do it once
//           on each corner and keep both blocks -- switching corners is then just CAM_SIDE.
//           Any L1/L2/R2 press aborts it.
//   B     : forget this session's calibration / baseline (back to config.hpp)
//   R1    : arm to CAMCHECK (comes down onto it from above, closed loop)   R2 : arm motor off (manual)
//   L1/L2 : arm up / down (plain voltage, manual)
//   X     : CAL dump on/off (table-tag corner lines for tools/calib_fit.py)
//   Y     : hold the display        RIGHT : colour-tuning view (every colour box + counts per colour);
//           12 colours = 3 decal sets (BRACE / STRIP / DECAL) x 4, swapped through sensor ids 1..4 frame by frame.
//           In that view:  B = which set: ALL (cycling) -> BRACE -> STRIP -> DECAL (one set held, its boxes alone)
//                          UP / DOWN = hue range +/-2, X = saturation range (the picked set, or all sets on ALL);
//                          the terminal prints the rows to paste into config.hpp VISION_SETS
//                          LEFT = log every marker: predicted vs seen box (MK lines) + unmatched boxes (XBOX lines)
//   LEFT  : colour detection ON/OFF A/B test        UP / DOWN : which table tag to show
// PASS
//   * At CHECK: 12/12 blocks (RIGHT camera; 8/12 if the thin old decals are not reported), no SIDE warning.
//     "model err" under ~1.5 px after A.
//   * A prints "AUTOCAL ok", rms under ~1 px, 1-sigma under ~1 deg / ~0.3 in; run A twice: answers agree.
//   * Robot still: dPitch / dYaw steady (the "sd" numbers) within 0.3 deg.
//   * Bump the camera ~2 deg by hand: dYaw/dPitch follow; put it back: returns to ~0.
//   * A table tag at a taped spot reads within 0.5 in.
#include "main.h"
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <vector>
#include "tracker/config.hpp"
#include "tracker/mount.hpp"
#include "tracker/geometry.hpp"
#include "tracker/tag_measure.hpp"
#include "tracker/color_ref.hpp"
#include "tracker/autocal.hpp"
#include "tracker/arm_control.hpp"

using namespace trk;

static pros::Controller master(pros::E_CONTROLLER_MASTER);
static pros::AIVision vision(cfg::PORT_AIVISION);
static pros::adi::AnalogIn armPot(cfg::ADI_ARM_POT);
static pros::Motor armMotor(cfg::PORT_ARM);
static const CameraModel CAM_CONFIG = cameraFromConfig();   // auto-cal result if pasted, else tape measure
static const CameraModel CAM_PRIOR = cameraNominal();       // tape measure: the auto-cal starting point / prior
static const char* COLNAME[5] = {"?", "CYAN   ", "MAGENTA", "ORANGE ", "VIOLET "};

// Colour signatures in use: 3 decal sets x 4 colours (start = config.hpp VISION_SETS; colour view UP/DOWN/X change
// the ranges live). Only one set sits in the sensor (ids 1..4) at a time; SetCycle swaps them.
static const char* SETNAME[cfg::VIS_N_SETS] = {"BRACE", "STRIP", "DECAL"};
static float hueR[cfg::VIS_N_SETS][4], satR[cfg::VIS_N_SETS][4];
static SetCycle cyc;
static void loadSet(int p) {
  for (int i = 0; i < 4; ++i) {
    const auto& c = cfg::VISION_SETS[p][i];
    vision.set_color({(std::uint8_t)(i + 1), c.r, c.g, c.b, hueR[p][i], satR[p][i]});
  }
}
static void printSetRows(int p, const char* when) {  // paste-ready rows for config.hpp VISION_SETS[p]
  std::printf("\n// VISION_SETS %s rows %s:\n", SETNAME[p], when);
  for (int i = 0; i < 4; ++i) {
    const auto& c = cfg::VISION_SETS[p][i];
    std::printf("    {%d, %d, %d, %.1ff, %.2ff},   // %s\n", c.r, c.g, c.b, hueR[p][i], satR[p][i], COLNAME[i + 1]);
  }
}
static void dumpSensorColors(const char* when) {     // what the SENSOR holds for ids 1..7 right now
  std::printf("\n// AI Vision colours %s (id: r g b hue sat):\n", when);
  for (int id = 1; id <= 7; ++id) {
    const auto c = vision.get_color(id);
    if (c.id != id || (c.red == 0 && c.green == 0 && c.blue == 0 && c.hue_range == 0)) { std::printf("//   %d: (none)\n", id); continue; }
    std::printf("//   %d: %3d %3d %3d  %5.1f %4.2f   -> {%d, %d, %d, %.1ff, %.2ff},\n", id, c.red, c.green, c.blue, c.hue_range,
                c.saturation_range, c.red, c.green, c.blue, c.hue_range, c.saturation_range);
  }
}

void initialize() {
  // 1) BEFORE touching it: whatever the last program left in the sensor. Run the OLD VEXcode program first (no power
  //    cycle in between) and this may print its trained colours -- only a starting point: config.hpp VISION_SETS
  //    wants each decal's colours taught WHERE THAT DECAL SITS.
  dumpSensorColors("left in the sensor by the LAST program (e.g. VEXcode)");
  vision.reset();
  vision.set_tag_family(pros::AivisionTagFamily::tag_21H7);
  for (int p = 0; p < cfg::VIS_N_SETS; ++p)
    for (int i = 0; i < 4; ++i) { hueR[p][i] = cfg::VISION_SETS[p][i].hue_range; satR[p][i] = cfg::VISION_SETS[p][i].sat_range; }
  for (int p = 0; p < cfg::VIS_N_SETS; ++p) {   // load + read back each set once: what the sensor really accepts
    loadSet(p);
    char when[64]; std::snprintf(when, sizeof when, "set %s now loaded (config.hpp VISION_SETS)%s", SETNAME[p],
                                 cfg::VIS_SET_ENABLED[p] ? "" : " -- DISABLED");
    dumpSensorColors(when);
  }
  loadSet(cyc.reset(pros::millis()));
  vision.enable_detection_types(pros::AivisionModeType::tags, pros::AivisionModeType::colors);
  armMotor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  pros::screen::print(pros::E_TEXT_MEDIUM, 0, "LINKS 701 camera test (arm markers) %s corner lens X%.1f Y%+.1f Z%.1f %s",
                      cfg::CAM_SIDE > 0 ? "LEFT" : "RIGHT", CAM_CONFIG.xoff, CAM_CONFIG.yoff, CAM_CONFIG.height,
                      haveAutocal(cfg::CAM_SIDE) ? "(autocal)" : "(tape)");
}
void disabled() {}
void competition_initialize() {}
void autonomous() {}

static void printPasteBlock(const CalResult& C, int side, const double* refU, const double* refV, double refDeg) {
  std::printf("\n// ---- paste into include/tracker/config.hpp (camera_test A, %lu ms) ----\n", (unsigned long)pros::millis());
  const char* S = side > 0 ? "LEFT" : "RIGHT";       // replace THIS corner's lines only
  std::printf("// %s corner:\n", S);
  std::printf("constexpr bool   CAL_%s_VALID = true;\n", S);
  std::printf("constexpr double CAL_%s_X_IN = %.3f, CAL_%s_Y_IN = %.3f, CAL_%s_Z_IN = %.3f;\n", S, C.cam.xoff, S, C.cam.yoff, S, C.cam.height);
  std::printf("constexpr double CAL_%s_PITCH_DEG = %.3f, CAL_%s_YAW_DEG = %.3f, CAL_%s_ROLL_DEG = %.3f;\n",
              S, rad2deg(C.cam.pitch), S, rad2deg(C.cam.yaw), S, rad2deg(C.cam.roll));
  std::printf("constexpr double  REF_%s_U[MAX_MARKERS] = {", S);
  for (int k = 0; k < MAXM; ++k) std::printf("%.1f%s", refU[k], k + 1 < MAXM ? ", " : "};\n");
  std::printf("constexpr double  REF_%s_V[MAX_MARKERS] = {", S);
  for (int k = 0; k < MAXM; ++k) std::printf("%.1f%s", refV[k], k + 1 < MAXM ? ", " : "};\n");
  std::printf("constexpr double  REF_%s_DEG = %.2f;\n", S, refDeg);
  std::printf("// rms %.2f px over %d sightings; 1-sigma P %.2f Y %.2f R %.2f deg, X %.2f Y %.2f Z %.2f in\n",
              C.rmsPx, C.nObs, C.sig[0], C.sig[1], C.sig[2], C.sig[3], C.sig[4], C.sig[5]);
  std::printf("// change from the tape measure: P %+.2f Y %+.2f R %+.2f deg, X %+.2f Y %+.2f Z %+.2f in\n",
              rad2deg(C.d[0]), rad2deg(C.d[1]), rad2deg(C.d[2]), C.d[3], C.d[4], C.d[5]);
  std::printf("// then USE_DECAL_REF = true (and run A on the other corner too)\n\n");
}

void opcontrol() {
  const int side = cfg::CAM_SIDE;
  int nm; const ArmMarker* mk = markerSet(side, nm);
  CameraModel cam = CAM_CONFIG;                 // the model in use (changes after A)
  double refU[MAXM], refV[MAXM], refDeg = 0;
  auto loadConfigBase = [&]() {
    int n = 0;
    const MarkBase B = markerBaseline(side);          // this corner's baseline from config.hpp
    for (int k = 0; k < MAXM; ++k) { refU[k] = B.u[k]; refV[k] = B.v[k]; if (refU[k] != 0 || refV[k] != 0) ++n; }
    refDeg = B.deg;
    return n >= cfg::MARK_MIN_SOLVE;
  };
  bool haveBase = loadConfigBase();
  bool calDump = false, hold = false, colourView = false, colorsOn = true, closedLoop = false, above = false, logReq = false;
  int pick = 0, loop = 0;
  double d[3] = {0, 0, 0};
  double hist[30][3]; int hN = 0, hI = 0;
  double sd[3] = {0, 0, 0};
  MarkerResult R;
  double modelErr = 0;
  char calMsg[48] = "A = auto-calibrate";
  // auto-calibration sweep
  enum class Sw { OFF, ABOVE, DOWN, SETTLE, COLLECT } sw = Sw::OFF;
  int pose = 0; std::uint32_t swT0 = 0, settleT = 0;
  PoseAccum acc, checkAcc; CalObs obs[72]; int nObs = 0;
  arm::Joint armJ{cfg::ARM_KP, cfg::ARM_KD, cfg::ARM_KG, cfg::ARM_MAX_MV, cfg::ARM_MIN_DEG, cfg::ARM_MAX_DEG, cfg::ARM_TOL_DEG};
  auto goTo = [&](double deg, double armDeg) {    // closed loop, always arriving from above
    closedLoop = true; armJ.reset();
    above = armDeg <= deg + 3.0;
    armJ.setTarget(above ? deg + cfg::ARM_CAMCHECK_FROM_ABOVE_DEG : deg);
  };
  std::uint32_t winStart = pros::millis(); int winReads = 0, winChanges = 0, winTags = 0; double tagsPerRead = 0, updPerSec = 0;
  long lastHash = 0;
  std::vector<RawTag> tags; std::vector<Blob> blobs;
  while (true) {
    const int raw = std::abs(armPot.get_value());   // absolute reading, like the match program
    const bool potOk = arm::potOk(raw);
    const double armDeg = arm::armDegFromRaw(raw);   // measured pot table (config.hpp)
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A) && potOk && sw == Sw::OFF) {
      sw = Sw::ABOVE; pose = 0; nObs = 0; acc.reset(); checkAcc.reset(); swT0 = pros::millis();
      goTo(cfg::AUTOCAL_POSES_DEG[0], armDeg);
      std::snprintf(calMsg, sizeof calMsg, "AUTOCAL pose 1/%d ...", cfg::AUTOCAL_N_POSES);
    }
    // colour view: the sets UP/DOWN/X tune = the held one, or all of them while cycling (ALL)
    auto tuned = [&](int p) { return cyc.hold < 0 || cyc.hold == p; };
    auto afterTune = [&](const char* what) {
      loadSet(cyc.loaded);                       // the set in the sensor now takes the new ranges at once
      for (int p = 0; p < cfg::VIS_N_SETS; ++p) if (tuned(p)) printSetRows(p, what);
    };
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
      if (colourView) {                 // colour view: B = which set (ALL cycling -> BRACE -> STRIP -> DECAL held)
        cyc.hold = cyc.hold + 1 >= cfg::VIS_N_SETS ? -1 : cyc.hold + 1;
        loadSet(cyc.reset(pros::millis()));
        blobs.clear();
        std::printf("COLOUR SET %s\n", cyc.hold < 0 ? "ALL (cycling)" : SETNAME[cyc.hold]);
      } else {
        cam = CAM_CONFIG; haveBase = loadConfigBase(); hN = hI = 0; d[0] = d[1] = d[2] = 0;
        std::snprintf(calMsg, sizeof calMsg, "back to config.hpp");
      }
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
      if (colourView) {                 // colour view: X cycles the saturation range of the tuned set(s)
        static const float SAT[] = {0.20f, 0.35f, 0.50f, 0.70f, 1.00f};
        static int si = 1; si = (si + 1) % 5;
        for (int p = 0; p < cfg::VIS_N_SETS; ++p) if (tuned(p)) for (float& v : satR[p]) v = SAT[si];
        afterTune("after a saturation change (paste the rows you like)");
      } else calDump = !calDump;
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) colourView = !colourView;
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
      if (colourView) logReq = true;    // colour view: log predicted vs seen boxes at the next full frame
      else {
        colorsOn = !colorsOn;
        if (colorsOn) { vision.enable_detection_types(pros::AivisionModeType::colors); loadSet(cyc.reset(pros::millis())); }
        else vision.disable_detection_types(pros::AivisionModeType::colors);
        blobs.clear();
        winStart = pros::millis(); winReads = winChanges = winTags = 0;
      }
    }
    if (colourView) {                   // colour view: UP / DOWN widen / narrow the hue range of the tuned set(s)
      const int dh = master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP) ? 2 : master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN) ? -2 : 0;
      if (dh) {
        for (int p = 0; p < cfg::VIS_N_SETS; ++p)
          if (tuned(p)) for (float& v : hueR[p]) v = std::fmin(40.0f, std::fmax(1.0f, v + dh));
        afterTune("after a hue-range change (paste the rows you like)");
      }
    } else {
      if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) ++pick;
      if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN) && pick > 0) --pick;
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1) && potOk && sw == Sw::OFF) goTo(cfg::ARM_CAMCHECK_DEG, armDeg);
    const bool r2 = master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2);
    hold = master.get_digital(pros::E_CONTROLLER_DIGITAL_Y);
    const int lIn = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1) ? 1 : master.get_digital(pros::E_CONTROLLER_DIGITAL_L2) ? -1 : 0;
    if (lIn || r2 || !potOk) {
      if (sw != Sw::OFF) { sw = Sw::OFF; std::snprintf(calMsg, sizeof calMsg, "AUTOCAL aborted"); }
      if (lIn || r2) closedLoop = false;
    }
    if (closedLoop && potOk) {
      if (above && armDeg >= armJ.target - 1.5) { above = false; armJ.setTarget(armJ.target - cfg::ARM_CAMCHECK_FROM_ABOVE_DEG); }
      armMotor.move_voltage(armJ.output(armDeg, 0.01, armDeg));
    } else armMotor.move_voltage(lIn * cfg::ARM_MV);

    bool fresh = false, colorFull = false;
    if (loop % 2 == 0 && !hold) {
      tags.clear();
      std::vector<Blob> raw;            // this read's colour boxes (ids 1..4 = the set loaded now)
      long hsh = 0;
      for (const auto& o : vision.get_all_objects()) {
        if (pros::AIVision::is_type(o, pros::AivisionDetectType::tag)) {
          RawTag t; t.id = o.id; t.t_ms = pros::millis();
          t.u[0] = o.object.tag.x0; t.v[0] = o.object.tag.y0; t.u[1] = o.object.tag.x1; t.v[1] = o.object.tag.y1;
          t.u[2] = o.object.tag.x2; t.v[2] = o.object.tag.y2; t.u[3] = o.object.tag.x3; t.v[3] = o.object.tag.y3;
          tags.push_back(t); hsh = hsh * 131 + o.id * 7 + o.object.tag.x0 * 3 + o.object.tag.y2;
          if (calDump) std::printf("CAL,%lu,%d,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f\n", (unsigned long)t.t_ms, t.id,
                                   t.u[0], t.v[0], t.u[1], t.v[1], t.u[2], t.v[2], t.u[3], t.v[3]);
        } else if (pros::AIVision::is_type(o, pros::AivisionDetectType::color) && o.id >= 1 && o.id <= 4) {
          const auto& c = o.object.color;
          raw.push_back({o.id, c.xoffset + 0.5 * c.width, c.yoffset + 0.5 * c.height, (double)c.width, (double)c.height});
          hsh = hsh * 131 + c.xoffset + c.width;
        }
      }
      // colour sets: every read goes to the cycle (its settle time picks the usable ones); a FULL frame = the latest
      // merged boxes of every enabled set (or of the held set), tagged with their set
      if (colorsOn) {
        const int swap = cyc.onFrame(raw.data(), (int)raw.size(), pros::millis());
        if (swap >= 0) loadSet(swap);
        if (cyc.full()) {
          blobs.resize(cfg::VIS_N_SETS * SetCycle::MAXB);
          blobs.resize(cyc.take(blobs.data(), (int)blobs.size()));
          colorFull = true;
        }
      }
      fresh = hsh != lastHash;
      ++winReads; winTags += (int)tags.size(); if (fresh) ++winChanges; lastHash = hsh;
      if (pros::millis() - winStart > 2000) {
        const double s = (pros::millis() - winStart) / 1000.0;
        tagsPerRead = winReads ? (double)winTags / winReads : 0; updPerSec = winChanges / s;
        std::printf("AB,%s,tags_per_read=%.2f,updates_per_s=%.1f\n", colorsOn ? "colour_ON" : "colour_OFF", tagsPerRead, updPerSec);
        winStart = pros::millis(); winReads = winChanges = winTags = 0;
      }
    }
    // ---- markers: only on a FULL colour frame (every decal set seen once) ----
    if (colorFull) {
      // with a baseline: self-check prediction; without (or during the sweep): the model, wider search
      const bool useBase = haveBase && sw == Sw::OFF;
      R = markerCheck(cam, side, blobs.data(), (int)blobs.size(), armDeg, useBase, refU, refV, refDeg,
                      useBase ? cfg::REF_SEARCH_PX : 20.0);
      if (logReq) {                     // colour view LEFT: predicted vs seen box per marker + unmatched boxes
        logReq = false;
        std::printf("\n// MK,k,set,colour,pred_u,pred_v,pred_w,pred_h,seen_u,seen_v,seen_w,seen_h,du,dv  (arm %.1f, %s)\n", armDeg,
                    cyc.hold < 0 ? "ALL sets" : SETNAME[cyc.hold]);
        std::vector<bool> usedBox(blobs.size(), false);
        for (int k = 0; k < nm; ++k) {
          double pu, pv, pw, ph;
          const bool pred = markerBox(cam, armDeg, mk[k], pu, pv, pw, ph);
          int bi = -1;
          if (R.seen[k])
            for (int i = 0; i < (int)blobs.size(); ++i)
              if (!usedBox[i] && sameSig(blobs[i], mk[k]) && blobs[i].u == R.u[k] && blobs[i].v == R.v[k]) { bi = i; break; }
          if (bi >= 0) usedBox[bi] = true;
          std::printf("MK,%d,%s,%s,", k, SETNAME[mk[k].panel], COLNAME[mk[k].color]);
          if (pred) std::printf("%.1f,%.1f,%.1f,%.1f,", pu, pv, pw, ph); else std::printf("-,-,-,-,");
          if (bi >= 0) std::printf("%.1f,%.1f,%.0f,%.0f,%+.1f,%+.1f\n", blobs[bi].u, blobs[bi].v, blobs[bi].w, blobs[bi].h,
                                   pred ? blobs[bi].u - pu : 0.0, pred ? blobs[bi].v - pv : 0.0);
          else std::printf("unseen\n");
        }
        for (int i = 0; i < (int)blobs.size(); ++i)
          if (!usedBox[i]) std::printf("XBOX,%s,%s,%.1f,%.1f,%.0f,%.0f\n", blobs[i].set >= 0 ? SETNAME[blobs[i].set] : "?",
                                       COLNAME[blobs[i].color], blobs[i].u, blobs[i].v, blobs[i].w, blobs[i].h);
      }
      // model error: how far the seen blocks are from the CURRENT model (no baseline) -- ~1 px after a good A
      {
        double s2 = 0; int n = 0;
        for (int k = 0; k < nm; ++k) {
          if (!R.seen[k]) continue;
          Pixel p; if (!markerPixel(cam, armDeg, mk[k], p)) continue;
          s2 += (R.u[k] - p.u) * (R.u[k] - p.u) + (R.v[k] - p.v) * (R.v[k] - p.v); ++n;
        }
        modelErr = n ? std::sqrt(s2 / n) : 0;
      }
      if (R.ok && potOk && std::fabs(armDeg - refDeg) <= cfg::REF_ARM_WINDOW_DEG) {
        for (int j = 0; j < 3; ++j) { d[j] = R.d[j]; hist[hI][j] = R.d[j]; }
        hI = (hI + 1) % 30; if (hN < 30) ++hN;
        for (int j = 0; j < 3; ++j) {
          double m = 0, v = 0;
          for (int i = 0; i < hN; ++i) m += hist[i][j];
          m /= hN;
          for (int i = 0; i < hN; ++i) v += (hist[i][j] - m) * (hist[i][j] - m);
          sd[j] = hN > 1 ? std::sqrt(v / (hN - 1)) : 0;
        }
        std::printf("DECAL,%lu,%.1f,%.3f,%.3f,%.3f,%.2f,%d\n", (unsigned long)pros::millis(), armDeg, rad2deg(d[0]), rad2deg(d[1]),
                    rad2deg(d[2]), R.rmsPx, R.n);
      }
    }

    // ---- auto-calibration sweep ----
    if (sw != Sw::OFF) {
      const double target = cfg::AUTOCAL_POSES_DEG[pose];
      const double err = std::fabs(armDeg - target);
      if (pros::millis() - swT0 > 8000) {                   // this pose never settled / saw nothing: skip it
        std::printf("AUTOCAL pose %+.0f skipped (%d frames)\n", target, acc.frames);
        acc.frames = cfg::AUTOCAL_FRAMES; sw = Sw::COLLECT;
      }
      switch (sw) {
        case Sw::ABOVE: if (!above) sw = Sw::DOWN; break;
        case Sw::DOWN: if (err <= cfg::CAMCHECK_SETTLE_DEG) { sw = Sw::SETTLE; settleT = pros::millis(); } break;
        case Sw::SETTLE:
          if (err > cfg::CAMCHECK_SETTLE_DEG) sw = Sw::DOWN;
          else if (pros::millis() - settleT >= 400) { sw = Sw::COLLECT; acc.reset(); }
          break;
        case Sw::COLLECT:
          if (colorFull && R.n > 0 && !R.sideWarn && acc.frames < cfg::AUTOCAL_FRAMES) acc.add(R, armDeg);
          if (acc.frames >= cfg::AUTOCAL_FRAMES) {
            const int added = acc.emit(obs, nObs, 72);
            std::printf("AUTOCAL pose %+.1f: %d blocks averaged over %d frames\n", acc.meanDeg(), added, acc.frames);
            if (std::fabs(target - cfg::ARM_CAMCHECK_DEG) < 0.01) checkAcc = acc;
            if (++pose < cfg::AUTOCAL_N_POSES) {
              swT0 = pros::millis(); sw = Sw::ABOVE; goTo(cfg::AUTOCAL_POSES_DEG[pose], armDeg);
              std::snprintf(calMsg, sizeof calMsg, "AUTOCAL pose %d/%d ...", pose + 1, cfg::AUTOCAL_N_POSES);
            } else {
              sw = Sw::OFF;
              const CalResult C = autoCalibrate(CAM_PRIOR, side, obs, nObs);
              std::printf("AUTOCAL %s (%s): %d sightings, rms %.2f px\n", C.ok ? "ok" : "FAILED", C.why, C.nObs, C.rmsPx);
              if (C.ok) {
                cam = C.cam;
                int nb = 0;
                for (int k = 0; k < MAXM; ++k) {
                  const bool use = checkAcc.cnt[k] > 0 && checkAcc.cnt[k] * 2 >= checkAcc.frames;
                  refU[k] = use ? checkAcc.su[k] / checkAcc.cnt[k] : 0; refV[k] = use ? checkAcc.sv[k] / checkAcc.cnt[k] : 0;
                  if (use) ++nb;
                }
                refDeg = checkAcc.meanDeg(); haveBase = nb >= cfg::MARK_MIN_SOLVE; hN = hI = 0; d[0] = d[1] = d[2] = 0;
                printPasteBlock(C, side, refU, refV, refDeg);
                std::snprintf(calMsg, sizeof calMsg, "AUTOCAL ok rms %.2f px base %d", C.rmsPx, nb);
              } else {
                std::snprintf(calMsg, sizeof calMsg, "AUTOCAL FAILED: %.30s", C.why);
              }
              goTo(cfg::ARM_CAMCHECK_DEG, armDeg);
            }
          }
          break;
        default: break;
      }
    }

    const CameraModel camNow = applyEuler(cam, d);
    const RawTag* tt = tags.empty() ? nullptr : &tags[pick % tags.size()];
    TableTagMeas m; if (tt) m = measureTableTag(camNow, *tt, cfg::TABLE_TAG_Z_IN, cfg::TAG_QUAD_IN, cfg::SIDE_TOL_FRAC);

    if (loop % 10 == 0) {
      pros::screen::print(pros::E_TEXT_MEDIUM, 1, "tags %d boxes %d colour %s cal %s arm %s%5.1f %s %s       ", (int)tags.size(), (int)blobs.size(),
                          colorsOn ? "ON " : "OFF", calDump ? "ON " : "off", potOk ? "" : "POT! ", armDeg, closedLoop ? "->target" : "",
                          hold ? "HOLD" : "");
      if (colourView) {
        int cnt[cfg::VIS_N_SETS][5] = {};
        for (const auto& b : blobs) if (b.color >= 1 && b.color <= 4 && b.set >= 0 && b.set < cfg::VIS_N_SETS) ++cnt[b.set][b.color];
        const int ts = cyc.hold >= 0 ? cyc.hold : 0;   // the ranges shown = the held set's (or BRACE on ALL)
        pros::screen::print(pros::E_TEXT_MEDIUM, 8, "set %-5s B%d%d%d%d S%d%d%d%d D%d%d%d%d hue %.0f sat %.2f (B set, UP/DN, X, LEFT log)  ",
                            cyc.hold < 0 ? "ALL" : SETNAME[cyc.hold], cnt[0][1], cnt[0][2], cnt[0][3], cnt[0][4], cnt[1][1], cnt[1][2],
                            cnt[1][3], cnt[1][4], cnt[2][1], cnt[2][2], cnt[2][3], cnt[2][4], hueR[ts][0], satR[ts][0]);
        for (int i = 0; i < 6; ++i) {
          if (i < (int)blobs.size()) pros::screen::print(pros::E_TEXT_MEDIUM, 2 + i, "%s %s box at (%3.0f, %3.0f) %2.0fx%2.0f px          ",
                                                         blobs[i].set >= 0 ? SETNAME[blobs[i].set] : "?    ", COLNAME[blobs[i].color],
                                                         blobs[i].u, blobs[i].v, blobs[i].w, blobs[i].h);
          else pros::screen::print(pros::E_TEXT_MEDIUM, 2 + i, "                                                ");
        }
      } else {
        pros::screen::print(pros::E_TEXT_MEDIUM, 2, "%s markers: %d/%d  %s  baseline %s (at %.1f)  rms %.2f px          ", side > 0 ? "LEFT" : "RIGHT",
                            R.n, nm, R.sideWarn ? "SIDE! fits the OTHER corner" : "side ok", haveBase ? "set" : "NOT SET (A)", refDeg, R.rmsPx);
        pros::screen::print(pros::E_TEXT_MEDIUM, 3, "change dPitch %+6.2f dYaw %+6.2f dRoll %+6.2f  (sd %.2f %.2f %.2f)    ",
                            rad2deg(d[0]), rad2deg(d[1]), rad2deg(d[2]), rad2deg(sd[0]), rad2deg(sd[1]), rad2deg(sd[2]));
        pros::screen::print(pros::E_TEXT_MEDIUM, 4, "model err %4.1f px  lens X%.2f Y%+.2f Z%.2f P%.1f Y%+.1f R%.1f    ", modelErr,
                            cam.xoff, cam.yoff, cam.height, rad2deg(cam.pitch), rad2deg(cam.yaw), rad2deg(cam.roll));
        pros::screen::print(pros::E_TEXT_MEDIUM, 5, "%-34s  A/B colour %s: %.2f tags/read %.1f upd/s   ", calMsg, colorsOn ? "ON " : "OFF",
                            tagsPerRead, updPerSec);
        if (tt) pros::screen::print(pros::E_TEXT_MEDIUM, 6, "table tag %d: %s X %6.2f  Y %+6.2f in  size %3.0fx%3.0f px       ",
                                    tt->id, m.ok ? "  " : "??", m.center.x, m.center.y, m.pixW, m.pixH);
        else pros::screen::print(pros::E_TEXT_MEDIUM, 6, "no table tag in view                                          ");
        pros::screen::print(pros::E_TEXT_MEDIUM, 7, "pattern shift %+4.0f %+4.0f px (big = model far off: run A)          ", R.shiftU, R.shiftV);
      }
    }
    switch (loop % 15) {
      case 0: master.print(0, 0, "%sM%d/%d %+4.1f %+4.1f  ", R.sideWarn ? "SIDE! " : "", R.n, nm, rad2deg(d[0]), rad2deg(d[1])); break;
      case 5:
        if (sw != Sw::OFF) master.print(1, 0, "AUTOCAL %d/%d        ", pose + 1, cfg::AUTOCAL_N_POSES);
        else if (tt) master.print(1, 0, "T%-2d X%5.1f Y%+5.1f  ", tt->id, m.center.x, m.center.y);
        else master.print(1, 0, "no table tag        ");
        break;
      case 10: master.print(2, 0, "arm%+5.1f %s     ", armDeg, haveBase ? "base" : "noBase"); break;
    }
    ++loop;
    pros::delay(10);
  }
}
