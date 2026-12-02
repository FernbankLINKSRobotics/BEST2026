// pot_test v5 -- LINKS 701 potentiometer bench test: raw readings, calibration capture, preset teaching (PROS 4).
// Uses the MATCH program's config.hpp + tracker/arm_control.hpp: the same raw->degree tables, the same
// ground-referenced FlapJack, the same arm-dependent FlapJack stops and pinned-end protection, the same controller.
// Build: `pros c new pot_test`, replace src/main.cpp, copy the main robot's include/tracker/ into include/, `pros mu`,
// `pros terminal` (the paste blocks print there).
//
// PORTS (config.hpp)  A = arm pot (axle 2), B = FlapJack pot, Smart 4 = arm motor, Smart 5 = FlapJack motor
// Nothing moves when the program starts (manual mode, motors off).
//
// CONTROLS
//   L1 / L2   : arm up / down        R1 / R2 : FlapJack tip up / down
//               MANUAL mode = plain voltage. CLOSED mode = they move the targets (the FlapJack holds its GROUND angle).
//   A         : CLOSED-loop HOLD here (targets = where the joints are now). A again = back to MANUAL.
//   B         : STOP -- motors off, MANUAL, clears a RUN! fault
//   UP / DOWN : choose an item (controller line 3): arm presets, then CAL / STOP capture points
//   X + RIGHT : STORE the chosen item: preset = current arm angle; CAL/STOP = current raw readings. Prints the block.
//   RIGHT     : GO TO the chosen preset (closed loop, arm comes down onto it from above; FlapJack level)
//   LEFT      : GO TO STOW
//   X + LEFT  : print the whole paste block for config.hpp
//   Y (hold)  : GEAR PLAY meter: hold the joints still, wiggle each pot gear by hand; on release the min..max raw
//               (counts and degrees) prints -- that is the play to take up with a rubber band.
// CALIBRATION ORDER: capture the CAL points (phone level / square on the fork and arm), X+LEFT, paste into
// config.hpp, REBUILD this program, then teach presets -- degrees on screen always use the config.hpp tables.
#include "main.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include "tracker/config.hpp"
#include "tracker/arm_control.hpp"

static pros::Controller master(pros::E_CONTROLLER_MASTER);
static pros::Motor armMotor(cfg::PORT_ARM), fjMotor(cfg::PORT_FLAPJACK);
static pros::adi::AnalogIn armPot(cfg::ADI_ARM_POT), fjPot(cfg::ADI_FJ_POT);

// ---------------- items: presets (arm angle) and capture points (raw readings) ----------------
enum Kind { PRESET, CAPTURE };
enum Cap { C_LEVEL, C_ARM_UP, C_ARM_BOTTOM, C_FJ_DOWN, C_FJ_UP, C_BACK_FJ_UP, C_START, C_FJ_LO, C_FJ_HI };
struct Item { const char* name; Kind kind; int idx; };
constexpr int NPRESET = 9;
static double preset[NPRESET] = {cfg::ARM_STOW_DEG, cfg::ARM_PLATE_CHECK_DEG, cfg::ARM_DOOR_OPEN_DEG, cfg::ARM_TOP3_BREAD_DEG,
                                 cfg::ARM_MEAT_L2_DEG, cfg::ARM_LEVEL1_DEG, cfg::ARM_AUTO_CARRY_DEG, cfg::ARM_AUTO_PLACE_DEG,
                                 cfg::ARM_AUTO_RELEASE_DEG};
static const char* presetCfg[NPRESET] = {"(STOW: ARM_RAW_STOW)", "ARM_PLATE_CHECK_DEG", "ARM_DOOR_OPEN_DEG", "ARM_TOP3_BREAD_DEG",
                                         "ARM_MEAT_L2_DEG", "ARM_LEVEL1_DEG", "ARM_AUTO_CARRY_DEG", "ARM_AUTO_PLACE_DEG",
                                         "ARM_AUTO_RELEASE_DEG"};
static const Item ITEMS[] = {
  {"STOW", PRESET, 0}, {"PLATE_CHECK", PRESET, 1}, {"DOOR_OPEN", PRESET, 2}, {"TOP3_BREAD", PRESET, 3},
  {"MEAT_L2", PRESET, 4}, {"LEVEL1", PRESET, 5}, {"AUTO_CARRY", PRESET, 6}, {"AUTO_PLACE", PRESET, 7},
  {"AUTO_RELEASE", PRESET, 8},
  {"CAL arm+FJ LEVEL", CAPTURE, C_LEVEL}, {"CAL arm UP,FJ lvl", CAPTURE, C_ARM_UP},
  {"CAL arm BOT,FJ lvl", CAPTURE, C_ARM_BOTTOM}, {"CAL arm lvl,FJ DN", CAPTURE, C_FJ_DOWN},
  {"CAL arm lvl,FJ UP", CAPTURE, C_FJ_UP}, {"CAL arm BACK,FJ UP", CAPTURE, C_BACK_FJ_UP},
  {"START pose", CAPTURE, C_START}, {"STOP FJ lowest", CAPTURE, C_FJ_LO}, {"STOP FJ highest", CAPTURE, C_FJ_HI}};
constexpr int NITEMS = sizeof ITEMS / sizeof ITEMS[0];

// captured raw values (start from config.hpp so an uncaptured line prints unchanged)
static double armUp = cfg::ARM_CAL_RAW[0], armLevel = cfg::ARM_CAL_RAW[1], armBottom = cfg::ARM_CAL_RAW[2];
static double fjDown = cfg::FJ_CAL_RAW[0], fjLevel = cfg::FJ_CAL_RAW[1], fjUp = cfg::FJ_CAL_RAW[2];
static double armBack = cfg::FJ_SHIFT_ARM_RAW[0];
static double shiftCounts[4] = {cfg::FJ_SHIFT_COUNTS[0], cfg::FJ_SHIFT_COUNTS[1], cfg::FJ_SHIFT_COUNTS[2], cfg::FJ_SHIFT_COUNTS[3]};
static double limArm[4] = {cfg::FJ_LIM_ARM_RAW[0], cfg::FJ_LIM_ARM_RAW[1], cfg::FJ_LIM_ARM_RAW[2], cfg::FJ_LIM_ARM_RAW[3]};
static double limLo[4] = {cfg::FJ_LIM_LO_RAW[0], cfg::FJ_LIM_LO_RAW[1], cfg::FJ_LIM_LO_RAW[2], cfg::FJ_LIM_LO_RAW[3]};
static double limHi[4] = {cfg::FJ_LIM_HI_RAW[0], cfg::FJ_LIM_HI_RAW[1], cfg::FJ_LIM_HI_RAW[2], cfg::FJ_LIM_HI_RAW[3]};
static int startArm = cfg::ARM_RAW_START, startFj = cfg::FJ_RAW_START;
static double fjUpAtBack = cfg::FJ_CAL_RAW[2] + cfg::FJ_SHIFT_COUNTS[0];
static double fjLevelAtUp = cfg::FJ_CAL_RAW[1] + cfg::FJ_SHIFT_COUNTS[1], fjLevelAtBottom = cfg::FJ_CAL_RAW[1] + cfg::FJ_SHIFT_COUNTS[3];

static int nearestArmPose(int ra) {               // which of back / up / level / bottom the arm is closest to
  const double p[4] = {armBack, armUp, armLevel, armBottom};
  int best = 0;
  for (int i = 1; i < 4; ++i) if (std::fabs(ra - p[i]) < std::fabs(ra - p[best])) best = i;
  return best;
}

static void printBlock() {
  shiftCounts[0] = fjUpAtBack - fjUp; shiftCounts[1] = fjLevelAtUp - fjLevel; shiftCounts[2] = 0;
  shiftCounts[3] = fjLevelAtBottom - fjLevel;
  std::printf("\n// ---- paste into include/tracker/config.hpp (pot_test v5) -- then REBUILD pot_test before teaching presets ----\n");
  std::printf("constexpr double ARM_CAL_RAW[ARM_CAL_N] = {%.1f, %.1f, %.1f};   // arm straight UP | LEVEL | full bottom\n", armUp, armLevel, armBottom);
  std::printf("constexpr double FJ_CAL_RAW[FJ_CAL_N] = {%.1f, %.1f, %.1f};      // fork straight DOWN | LEVEL | straight UP (arm level)\n", fjDown, fjLevel, fjUp);
  std::printf("constexpr double FJ_SHIFT_ARM_RAW[FJ_SHIFT_N] = {%.1f, %.1f, %.1f, %.1f};   // arm full back | up | level | bottom\n", armBack, armUp, armLevel, armBottom);
  std::printf("constexpr double FJ_SHIFT_COUNTS[FJ_SHIFT_N]  = {%.1f, %.1f, %.1f, %.1f};\n", shiftCounts[0], shiftCounts[1], shiftCounts[2], shiftCounts[3]);
  std::printf("constexpr int    ARM_RAW_LIMIT_BACK = %d;\nconstexpr int    ARM_RAW_STOW       = %d;\n", (int)std::lround(armBack), (int)std::lround(armBack) + 10);
  std::printf("constexpr int    ARM_RAW_LIMIT_DOWN = %d;\nconstexpr int    ARM_RAW_START      = %d;\n", (int)std::lround(armBottom) - 2, startArm);
  std::printf("constexpr double FJ_LIM_ARM_RAW[FJ_LIM_N] = {%.1f, %.1f, %.1f, %.1f};\n", limArm[0], limArm[1], limArm[2], limArm[3]);
  std::printf("constexpr double FJ_LIM_LO_RAW[FJ_LIM_N]  = {%.1f, %.1f, %.1f, %.1f};\n", limLo[0], limLo[1], limLo[2], limLo[3]);
  std::printf("constexpr double FJ_LIM_HI_RAW[FJ_LIM_N]  = {%.1f, %.1f, %.1f, %.1f};\n", limHi[0], limHi[1], limHi[2], limHi[3]);
  std::printf("constexpr int    FJ_RAW_START = %d;\n", startFj);
  for (int i = 1; i < NPRESET; ++i) std::printf("constexpr double %-21s = %.1f;\n", presetCfg[i], preset[i]);
  std::printf("// (STOW is set by ARM_RAW_STOW above; PLATE_CARRY and CAMCHECK are 0 deg = arm level)\n\n");
}

void initialize() {
  armMotor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  fjMotor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  pros::screen::print(pros::E_TEXT_MEDIUM, 0, "LINKS 701 pot test v5 (config.hpp tables, FlapJack = ground angle)");
}
void disabled() {}
void competition_initialize() {}
void autonomous() {}

void opcontrol() {
  arm::Joint armJ{cfg::ARM_KP, cfg::ARM_KD, cfg::ARM_KG, cfg::ARM_MAX_MV, cfg::ARM_MIN_DEG, cfg::ARM_MAX_DEG, cfg::ARM_TOL_DEG};
  arm::Joint fjJ{cfg::FJ_KP, cfg::FJ_KD, cfg::FJ_KG, cfg::FJ_MAX_MV, cfg::FJ_MIN_DEG - 360, cfg::FJ_MAX_DEG + 360, cfg::FJ_TOL_DEG};
  bool closed = false, above = false, playOn = false;
  double fjTarget = 0, armFinal = 0;
  int chosen = 0, loop = 0;
  int pMinA = 4095, pMaxA = 0, pMinF = 4095, pMaxF = 0;
  const char* last = "manual (nothing moves until you ask)";
  char msg[64];
  const double dt = cfg::LOOP_MS / 1000.0;
  auto goTo = [&](double deg, double armDeg) {
    closed = true; armJ.reset(); fjJ.reset(); fjTarget = cfg::FJ_LEVEL_DEG; armFinal = deg;
    above = armDeg <= deg + 3.0;                      // come down onto it from above (gear play)
    armJ.setTarget(above ? deg + cfg::ARM_CAMCHECK_FROM_ABOVE_DEG : deg);
  };
  while (true) {
    const int ra = armPot.get_value(), rf = fjPot.get_value();
    const bool okA = arm::potOk(ra), okF = arm::potOk(rf);
    const double armDeg = arm::armDegFromRaw(ra);
    const double fjGround = arm::fjGroundFromRaw(rf, armDeg);
    double fjLo, fjHi; arm::fjGroundLimits(armDeg, fjLo, fjHi);
    const bool xHeld = master.get_digital(pros::E_CONTROLLER_DIGITAL_X);
    const bool dL = master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT);
    const bool dU = master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP);
    const bool dD = master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN);
    const bool dR = master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT);
    const Item& it = ITEMS[chosen];

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) { closed = false; armJ.reset(); fjJ.reset(); last = "STOP"; }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      if (closed) { closed = false; last = "manual"; }
      else { closed = true; above = false; armJ.reset(); fjJ.reset(); armJ.setTarget(armDeg); fjTarget = fjGround; last = "HOLD here"; }
    }
    if (dU) chosen = (chosen + NITEMS - 1) % NITEMS;
    if (dD) chosen = (chosen + 1) % NITEMS;
    if (xHeld && dL) { printBlock(); last = "block printed"; }
    else if (dL) { goTo(cfg::ARM_STOW_DEG, armDeg); last = "-> STOW"; }
    if (xHeld && dR) {                                 // STORE
      if (it.kind == PRESET) {
        if (it.idx == 0) std::printf("STOW is ARM_RAW_STOW: arm raw now %d (keep ~10 counts short of the back stop)\n", ra);
        else preset[it.idx] = armDeg;
      } else {
        switch (it.idx) {
          case C_LEVEL: armLevel = ra; fjLevel = rf; break;
          case C_ARM_UP: armUp = ra; fjLevelAtUp = rf; break;
          case C_ARM_BOTTOM: armBottom = ra; fjLevelAtBottom = rf; break;
          case C_FJ_DOWN: fjDown = rf; break;
          case C_FJ_UP: fjUp = rf; break;
          case C_BACK_FJ_UP: armBack = ra; fjUpAtBack = rf; break;
          case C_START: startArm = ra; startFj = rf; break;
          case C_FJ_LO: { const int i = nearestArmPose(ra); limArm[i] = ra; limLo[i] = rf; break; }
          case C_FJ_HI: { const int i = nearestArmPose(ra); limArm[i] = ra; limHi[i] = rf; break; }
          default: break;
        }
      }
      std::snprintf(msg, sizeof msg, "stored %s (arm %d fj %d)", it.name, ra, rf); last = msg;
      printBlock();
    } else if (dR && it.kind == PRESET) { goTo(preset[it.idx], armDeg); last = "-> preset"; }

    // gear play meter
    const bool yHeld = master.get_digital(pros::E_CONTROLLER_DIGITAL_Y);
    if (yHeld && !playOn) { playOn = true; pMinA = pMinF = 4095; pMaxA = pMaxF = 0; }
    if (playOn) {
      pMinA = std::min(pMinA, ra); pMaxA = std::max(pMaxA, ra); pMinF = std::min(pMinF, rf); pMaxF = std::max(pMaxF, rf);
      if (!yHeld) {
        playOn = false;
        std::printf("PLAY arm raw %d..%d = %d counts (%.1f deg)   FJ raw %d..%d = %d counts (%.1f deg)\n", pMinA, pMaxA, pMaxA - pMinA,
                    std::fabs(arm::armDegFromRaw(pMinA) - arm::armDegFromRaw(pMaxA)), pMinF, pMaxF, pMaxF - pMinF,
                    std::fabs(arm::fjPotDegFromRaw(pMinF) - arm::fjPotDegFromRaw(pMaxF)));
        std::snprintf(msg, sizeof msg, "play arm %d  FJ %d counts", pMaxA - pMinA, pMaxF - pMinF); last = msg;
      }
    }

    // motors
    const int lIn = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1) ? 1 : master.get_digital(pros::E_CONTROLLER_DIGITAL_L2) ? -1 : 0;
    const int rIn = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1) ? 1 : master.get_digital(pros::E_CONTROLLER_DIGITAL_R2) ? -1 : 0;
    int armMv = lIn * cfg::ARM_MV, fjMv = rIn * cfg::FLAPJACK_MV;
    if (closed && okA) {
      if (lIn) { armJ.setTarget(armJ.target + lIn * cfg::ARM_RATE_DPS * dt); above = false; }
      if (above && armDeg >= armJ.target - 1.5) { above = false; armJ.setTarget(armFinal); }
      armMv = arm::blockPinnedEnd(armJ.output(armDeg, dt, armDeg), ra, false);
    }
    if (closed && okF) {
      if (rIn) fjTarget = std::fmin(cfg::FJ_MAX_DEG, std::fmax(cfg::FJ_MIN_DEG, fjTarget + rIn * cfg::FJ_RATE_DPS * dt));
      const double g = std::fmin(fjHi, std::fmax(fjLo, fjTarget));
      fjJ.setTarget(g);
      fjMv = arm::blockPinnedEnd(fjJ.output(fjGround, dt, fjGround), rf, true);
    }
    armMotor.move_voltage(armMv);
    fjMotor.move_voltage(fjMv);

    if (loop % 10 == 0) {
      auto st = [](bool ok, bool run, int raw) { return !ok ? "POT!" : run ? "RUN!" : arm::potAtEnd(raw) ? "END " : "    "; };
      pros::screen::print(pros::E_TEXT_MEDIUM, 1, "mode %-6s | %-40s", closed ? "CLOSED" : "MANUAL", last);
      pros::screen::print(pros::E_TEXT_MEDIUM, 2, "ARM raw %4d %s angle %+7.1f  target %+7.1f  limits %+.1f..%+.1f   ", ra,
                          st(okA, armJ.faulted, ra), armDeg, armJ.target, cfg::ARM_MIN_DEG, cfg::ARM_MAX_DEG);
      pros::screen::print(pros::E_TEXT_MEDIUM, 3, "FJ  raw %4d %s ground %+7.1f target %+7.1f  allowed %+.0f..%+.0f   ", rf,
                          st(okF, fjJ.faulted, rf), fjGround, fjTarget, fjLo, fjHi);
      pros::screen::print(pros::E_TEXT_MEDIUM, 4, "item %2d/%d %-20s %s     ", chosen + 1, NITEMS, it.name,
                          it.kind == PRESET ? "(RIGHT go, X+RIGHT teach)" : "(X+RIGHT capture raws)");
      pros::screen::print(pros::E_TEXT_MEDIUM, 5, "CAL raw arm up %.0f lvl %.0f bot %.0f back %.0f | FJ dn %.0f lvl %.0f up %.0f    ",
                          armUp, armLevel, armBottom, armBack, fjDown, fjLevel, fjUp);
      pros::screen::print(pros::E_TEXT_MEDIUM, 6, "out arm %5d mV  fj %5d mV   %s      ", armMv, fjMv, playOn ? "PLAY: wiggle the pot gears" : "");
      std::printf("POT,%lu,%d,%d,%.2f,%.2f,%d,%d\n", (unsigned long)pros::millis(), ra, rf, armDeg, fjGround, armMv, fjMv);
    }
    switch (loop % 15) {
      case 0:  master.print(0, 0, "A%4d %+6.1f %s  ", ra, armDeg, armJ.faulted ? "RUN!" : (okA ? "" : "POT!")); break;
      case 5:  master.print(1, 0, "F%4d %+6.1f %s  ", rf, fjGround, fjJ.faulted ? "RUN!" : (okF ? "" : "POT!")); break;
      case 10: master.print(2, 0, "%c%-17s", closed ? 'C' : 'M', it.name); break;
    }
    ++loop;
    pros::delay(cfg::LOOP_MS);
  }
}
