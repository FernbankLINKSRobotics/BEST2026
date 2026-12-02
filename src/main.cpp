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
//           in that view UP / DOWN = hue range +/-2 and X = saturation range (all 4 colours, live), and the
//           terminal prints the rows to paste into config.hpp VISION_COLORS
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

// Colour signatures in use (start = config.hpp VISION_COLORS; colour view UP/DOWN/X change them live).
static float hueR[4], satR[4];
static void dumpSensorColors(const char* when) {     // what the SENSOR holds for ids 1..7 right now
  std::printf("\n// AI Vision colours %s (id: r g b hue sat):\n", when);
  for (int id = 1; id <= 7; ++id) {
    const auto c = vision.get_color(id);
    if (c.id != id || (c.red == 0 && c.green == 0 && c.blue == 0 && c.hue_range == 0)) { std::printf("//   %d: (none)\n", id); continue; }
    std::printf("//   %d: %3d %3d %3d  %5.1f %4.2f   -> {%d, %d, %d, %.1ff, %.2ff},\n", id, c.red, c.green, c.blue, c.hue_range,
                c.saturation_range, c.red, c.green, c.blue, c.hue_range, c.saturation_range);
  }
}
static void loadColors() {
  for (int i = 0; i < 4; ++i) {
    const auto& c = cfg::VISION_COLORS[i];
    vision.set_color({(std::uint8_t)(i + 1), c.r, c.g, c.b, hueR[i], satR[i]});
  }
}

void initialize() {
  // 1) BEFORE touching it: whatever the last program left in the sensor. Run the OLD VEXcode program first (no power
  //    cycle in between) and this may print its trained colours -- copy them into config.hpp VISION_COLORS.
  dumpSensorColors("left in the sensor by the LAST program (e.g. VEXcode)");
  vision.reset();
  vision.set_tag_family(pros::AivisionTagFamily::tag_21H7);
  for (int i = 0; i < 4; ++i) { hueR[i] = cfg::VISION_COLORS[i].hue_range; satR[i] = cfg::VISION_COLORS[i].sat_range; }
  loadColors();
  dumpSensorColors("now loaded by camera_test (config.hpp VISION_COLORS)");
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
  bool calDump = false, hold = false, colourView = false, colorsOn = true, closedLoop = false, above = false;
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
    const int raw = armPot.get_value();
    const bool potOk = arm::potOk(raw);
    const double armDeg = arm::armDegFromRaw(raw);   // measured pot table (config.hpp)
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A) && potOk && sw == Sw::OFF) {
      sw = Sw::ABOVE; pose = 0; nObs = 0; acc.reset(); checkAcc.reset(); swT0 = pros::millis();
      goTo(cfg::AUTOCAL_POSES_DEG[0], armDeg);
      std::snprintf(calMsg, sizeof calMsg, "AUTOCAL pose 1/%d ...", cfg::AUTOCAL_N_POSES);
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
      cam = CAM_CONFIG; haveBase = loadConfigBase(); hN = hI = 0; d[0] = d[1] = d[2] = 0;
      std::snprintf(calMsg, sizeof calMsg, "back to config.hpp");
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
      if (colourView) {                 // colour view: X cycles the saturation range of all 4 colours
        static const float SAT[] = {0.20f, 0.35f, 0.50f, 0.70f, 1.00f};
        static int si = 1; si = (si + 1) % 5;
        for (float& v : satR) v = SAT[si];
        loadColors(); dumpSensorColors("after a saturation change (paste the rows you like)");
      } else calDump = !calDump;
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) colourView = !colourView;
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
      colorsOn = !colorsOn;
      if (colorsOn) vision.enable_detection_types(pros::AivisionModeType::colors);
      else vision.disable_detection_types(pros::AivisionModeType::colors);
      winStart = pros::millis(); winReads = winChanges = winTags = 0;
    }
    if (colourView) {                   // colour view: UP / DOWN widen / narrow the hue range of all 4 colours
      const int dh = master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP) ? 2 : master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN) ? -2 : 0;
      if (dh) {
        for (float& v : hueR) v = std::fmin(40.0f, std::fmax(1.0f, v + dh));
        loadColors(); dumpSensorColors("after a hue-range change (paste the rows you like)");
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

    bool fresh = false;
    if (loop % 2 == 0 && !hold) {
      tags.clear(); blobs.clear();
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
          blobs.push_back({o.id, c.xoffset + 0.5 * c.width, c.yoffset + 0.5 * c.height, (double)c.width, (double)c.height});
          hsh = hsh * 131 + c.xoffset + c.width;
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
      // with a baseline: self-check prediction; without (or during the sweep): the model, wider search
      const bool useBase = haveBase && sw == Sw::OFF;
      R = markerCheck(cam, side, blobs.data(), (int)blobs.size(), armDeg, useBase, refU, refV, refDeg,
                      useBase ? cfg::REF_SEARCH_PX : 20.0);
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
      if (R.ok && fresh && potOk && std::fabs(armDeg - refDeg) <= cfg::REF_ARM_WINDOW_DEG) {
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
          if (fresh && R.n > 0 && !R.sideWarn && acc.frames < cfg::AUTOCAL_FRAMES) acc.add(R, armDeg);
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
        int cnt[5] = {0, 0, 0, 0, 0};
        for (const auto& b : blobs) if (b.color >= 1 && b.color <= 4) ++cnt[b.color];
        pros::screen::print(pros::E_TEXT_MEDIUM, 8, "boxes C%d M%d O%d V%d | hue +/-%.0f sat %.2f (UP/DOWN hue, X sat)     ",
                            cnt[1], cnt[2], cnt[3], cnt[4], hueR[0], satR[0]);
        for (int i = 0; i < 6; ++i) {
          if (i < (int)blobs.size()) pros::screen::print(pros::E_TEXT_MEDIUM, 2 + i, "%s box at (%3.0f, %3.0f) %2.0fx%2.0f px              ",
                                                         COLNAME[blobs[i].color], blobs[i].u, blobs[i].v, blobs[i].w, blobs[i].h);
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
