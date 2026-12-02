// manual_version/main.cpp (FALLBACK: no pots / encoders) -- LINKS 701 robot program (PROS 4), MANUAL + OPTIONAL CAMERA version.
//
// Uses the four MC55 motors, the claw servo and -- IF IT IS PLUGGED IN -- the AI Vision sensor.
// It never touches the potentiometers, the IR wheel encoders (or their emitters) or any switch.
// The camera is checked every 0.5 s, so it can be plugged in (or re-plugged) while the program runs.
//
// NOTHING MOVES AT STARTUP:
//   - initialize() only sets brake modes (no voltage is sent).
//   - The claw servo port is NOT configured until the first claw command (D-pad or auto place).
//   - Setting up the camera (tag family, detection mode) moves nothing.
//   - Motors only run from a stick, a held bumper/trigger, or an auto the driver starts with Y + D-pad.
//
// BUTTON MAP
//   Left stick    : full-speed one-stick arcade (has priority over the right stick)
//   Right stick   : ~1/2-speed arcade (used only when the left stick is centred)
//   L1 / L2       : arm up / down while held   (released = motor off, brake)
//   R1 / R2       : FlapJack tip up / down while held
//   D-pad LEFT    : claw open          D-pad RIGHT : claw closed
//   D-pad UP      : claw finger up     D-pad DOWN  : claw finger down
//   Y + D-pad LEFT / RIGHT : start the Dining Room auto, searching LEFT / RIGHT (camera needed)
//   A, B, X       : not used
//   During the auto: any NEW press from 1 s after the start cancels it. Hands off the controller.
//
// BEFORE STARTING THE AUTO: there is no arm pot, so the program cannot put the arm in the carry pose.
// Set it by hand (plate held, about 4 in off the floor = the old AUTO_CARRY pose) before pressing Y + D-pad.
// The place step is TIMED (see PLACE_* below) instead of using the pot -- tune it on the practice table.
//
// Controller screen: line 1 = last action / auto state, line 2 = CAM OK / NO CAMERA, line 3 = claw or warning.
// Ports, speeds, claw positions and all auto tuning still come from include/tracker/config.hpp.
// AI-drafted starter code: disclose and cite per the 2026 Engineering Notebook rules.
#include "main.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "tracker/config.hpp"
#include "tracker/mount.hpp"
#include "tracker/dining_auto.hpp"

using namespace trk;

// ------------------------------ NO-POT PLACE TIMING (TUNE on the practice table) ------------------------------
// The plate HANGS from its PVC stem (config.hpp PLATE HOLDER): lower it onto the table, open the hook, lower the fork
// off the cap, back out (the fork slot is open at the front), THEN lift. Lifting before backing out re-picks the plate.
constexpr int PLACE_DOWN_MS    = 250;    // arm-down pulse that lowers the plate onto the table (carry -> place ~4 deg)
constexpr int PLACE_DOWN_MV    = 3000;   // gentle: gravity helps
constexpr int PLACE_RELEASE_MS = 300;    // after the hook opens: a further gentle down pulse drops the fork off the cap
constexpr int PLACE_UP_MS      = 250;    // arm-up pulse AFTER the auto has backed out
constexpr int CAM_CHECK_MS     = 500;    // how often to look for the camera

// ------------------------------ devices ------------------------------
static pros::Controller master(pros::E_CONTROLLER_MASTER);
static pros::Motor leftDrive(cfg::PORT_LEFT_DRIVE);     // MC55, negative port = reversed
static pros::Motor rightDrive(cfg::PORT_RIGHT_DRIVE);
static pros::Motor armMotor(cfg::PORT_ARM);             // MC55, main 4-bar arm
static pros::Motor flapjackMotor(cfg::PORT_FLAPJACK);   // MC55, FlapJack end (wrist)
static pros::AIVision vision(cfg::PORT_AIVISION);       // optional: everything works without it
static pros::adi::Port* clawServo = nullptr;            // created on the FIRST claw command

static const CameraModel CAM = cameraFromConfig();      // lens position from the riser mount (config.hpp)
static DiningAuto diningAuto(CAM);

// ------------------------------ buttons: read ONCE per loop ------------------------------
enum Btn { BL1, BL2, BR1, BR2, BUP, BDN, BLT, BRT, BA, BB, BX, BY, NBTN };
static const pros::controller_digital_e_t BTN_ID[NBTN] = {
    pros::E_CONTROLLER_DIGITAL_L1, pros::E_CONTROLLER_DIGITAL_L2, pros::E_CONTROLLER_DIGITAL_R1,
    pros::E_CONTROLLER_DIGITAL_R2, pros::E_CONTROLLER_DIGITAL_UP, pros::E_CONTROLLER_DIGITAL_DOWN,
    pros::E_CONTROLLER_DIGITAL_LEFT, pros::E_CONTROLLER_DIGITAL_RIGHT, pros::E_CONTROLLER_DIGITAL_A,
    pros::E_CONTROLLER_DIGITAL_B, pros::E_CONTROLLER_DIGITAL_X, pros::E_CONTROLLER_DIGITAL_Y};
static bool held[NBTN], pressed[NBTN];
static void readButtons() {
  for (int i = 0; i < NBTN; ++i) {
    held[i] = master.get_digital(BTN_ID[i]);
    pressed[i] = master.get_digital_new_press(BTN_ID[i]);   // one call per button per loop
  }
}
static bool anyPressed() { for (int i = 0; i < NBTN; ++i) if (pressed[i]) return true; return false; }

// ------------------------------ controller screen text ------------------------------
static char line1[20] = "Ready", line3[20] = "Claw: not set";
static char warnText[20] = "";
static std::uint32_t warnUntil = 0;
static void say(const char* s) { std::snprintf(line1, sizeof line1, "%s", s); }
static void warn(const char* s, int ms = 3000) { std::snprintf(warnText, sizeof warnText, "%s", s); warnUntil = pros::millis() + ms; }

// ------------------------------ claw ------------------------------
static void claw(int v, const char* name) {
  if (!clawServo) clawServo = new pros::adi::Port(cfg::ADI_CLAW_SERVO, pros::E_ADI_LEGACY_SERVO);
  clawServo->set_value(v);
  std::snprintf(line3, sizeof line3, "Claw: %s", name);
}

// ------------------------------ drive ------------------------------
static int clampMv(double mv) {
  if (mv > cfg::MC55_MAX_MV) mv = cfg::MC55_MAX_MV;
  if (mv < -cfg::MC55_MAX_MV) mv = -cfg::MC55_MAX_MV;
  return static_cast<int>(mv);
}
static void setDrive(double l, double r) {
  leftDrive.move_voltage(clampMv(l));
  rightDrive.move_voltage(clampMv(r));
}
static void driverDrive() {
  auto shape = [](int raw) {
    if (std::abs(raw) < cfg::STICK_DEADBAND) return 0.0;
    const double x = raw / 127.0;
    return cfg::SQUARED_INPUTS ? x * std::fabs(x) : x;
  };
  // AXES FLIPPED (Nov 13 2026): on this robot the Y axes turned it and the X axes drove it, so each stick's
  // X and Y are swapped here. "ly"/"ry" = forward/back, "lx"/"rx" = turn, whatever axis feeds them.
  //   Stick UP drives BACKWARD     -> put a minus in front of AXIS_FWD_SIGN below (set it to -1).
  //   Stick RIGHT turns the robot LEFT -> set AXIS_TURN_SIGN to -1.
  constexpr int AXIS_FWD_SIGN = 1, AXIS_TURN_SIGN = 1;
  const int ly = AXIS_FWD_SIGN  * master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);    // axis 4 -> forward
  const int lx = AXIS_TURN_SIGN * master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);    // axis 3 -> turn
  const int ry = AXIS_FWD_SIGN  * master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);   // axis 1 -> forward
  const int rx = AXIS_TURN_SIGN * master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);   // axis 2 -> turn
  double fwd, turn;
  if (std::abs(ly) > cfg::LEFT_PRIORITY_DB || std::abs(lx) > cfg::LEFT_PRIORITY_DB) {      // left stick: full speed
    fwd = shape(ly); turn = cfg::TURN_SCALE * shape(lx);
  } else if (std::abs(ry) >= cfg::STICK_DEADBAND || std::abs(rx) >= cfg::STICK_DEADBAND) { // right stick: slow
    fwd = cfg::RIGHT_STICK_SCALE * shape(ry); turn = cfg::RIGHT_STICK_SCALE * cfg::TURN_SCALE * shape(rx);
  } else {
    fwd = shape(ly); turn = cfg::TURN_SCALE * shape(lx);
  }
  double l = fwd + turn, r = fwd - turn;
  const double m = std::fmax(1.0, std::fmax(std::fabs(l), std::fabs(r)));   // full stick + turn still turns
  setDrive(l / m * cfg::MC55_MAX_MV, r / m * cfg::MC55_MAX_MV);
}

// ------------------------------ camera (optional) ------------------------------
static bool camOk = false;
static std::uint32_t camCheckT = 0;
// Looks for the camera every CAM_CHECK_MS. Configures it each time it (re)appears. Moves nothing.
static void updateCamera() {
  const std::uint32_t now = pros::millis();
  if (now - camCheckT < (std::uint32_t)CAM_CHECK_MS && camCheckT != 0) return;
  camCheckT = now;
  const bool present = vision.is_installed();
  if (present && !camOk) {
    vision.reset();
    vision.enable_detection_types(pros::AivisionModeType::tags);
    vision.set_tag_family(pros::AivisionTagFamily::tag_21H7);   // Circle21h7 (Rule 3.3.2.2.A.B)
  }
  if (!present && camOk) warn("CAMERA LOST");
  camOk = present;
}
// Returns false if the frame is IDENTICAL to the previous one (no new image yet).
static bool readTags(std::vector<RawTag>& tags) {
  static long prevHash = 0;
  tags.clear();
  if (!camOk) return false;
  long h = 17;
  const std::uint32_t now = pros::millis();
  for (const auto& o : vision.get_all_objects()) {
    if (!pros::AIVision::is_type(o, pros::AivisionDetectType::tag)) continue;
    RawTag t; t.id = o.id; t.t_ms = now;
    t.u[0] = o.object.tag.x0; t.v[0] = o.object.tag.y0; t.u[1] = o.object.tag.x1; t.v[1] = o.object.tag.y1;
    t.u[2] = o.object.tag.x2; t.v[2] = o.object.tag.y2; t.u[3] = o.object.tag.x3; t.v[3] = o.object.tag.y3;
    tags.push_back(t);
    h = h * 131 + o.id * 7 + o.object.tag.x0 * 3 + o.object.tag.y0 * 5 + o.object.tag.x2 + o.object.tag.y2 * 11;
  }
  const bool fresh = (h != prevHash) || tags.empty();
  prevHash = h;
  return fresh;
}

// ------------------------------ auto place (timed, no pot) ------------------------------
// Called every loop while the auto is in PLACE. Returns true when done. Returns the arm voltage in armMv.
static bool placeHook(bool firstCall, int& armMv) {
  static int phase = 0;
  static std::uint32_t t0 = 0;
  const std::uint32_t now = pros::millis();
  if (firstCall) { phase = 0; t0 = now; }
  const std::uint32_t dt = now - t0;
  armMv = 0;
  switch (phase) {
    case 0:                                                    // 1) lower the plate onto the table
      armMv = -PLACE_DOWN_MV;
      if (dt >= (std::uint32_t)PLACE_DOWN_MS) { phase = 1; t0 = now; claw(cfg::CLAW_OPEN, "open"); }
      return false;
    case 1:                                                    // 2) hook open, fork down off the cap (no lift!)
      armMv = -PLACE_DOWN_MV;
      if (dt >= (std::uint32_t)PLACE_RELEASE_MS) { phase = 2; return true; }
      return false;
    default: return true;
  }
}

// ------------------------------ PROS entry points ------------------------------
void initialize() {
  // Brake modes only -- no voltage, no servo signal. The camera is set up by updateCamera() if found.
  leftDrive.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);       // MC55: coast or brake only
  rightDrive.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  armMotor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  flapjackMotor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  updateCamera();
  pros::screen::print(pros::E_TEXT_MEDIUM, 1, "LINKS 701  MANUAL + CAMERA (no pots / encoders / switches)");
}

void disabled() {}
void competition_initialize() {}
void autonomous() {}   // BEST does not use VEX field control; the auto is button-launched.

void opcontrol() {
  int loop = 0;
  bool wasPlacing = false, autoWasRunning = false;
  std::uint32_t liftUntil = 0;
  std::uint32_t autoStartMs = 0;
  std::vector<RawTag> tags;
  while (true) {
    const double dt = cfg::LOOP_MS / 1000.0;
    readButtons();
    updateCamera();
    bool newFrame = false;
    if (loop % cfg::VISION_EVERY_N_LOOPS == 0) newFrame = readTags(tags);

    // ---- auto: cancel on any NEW press after the grace time, or if the camera disappears ----
    if (diningAuto.running()) {
      if (pros::millis() - autoStartMs > (std::uint32_t)cfg::AUTO_CANCEL_GRACE_MS && anyPressed()) {
        diningAuto.abort("driver cancelled");
        for (int i = 0; i < NBTN; ++i) pressed[i] = false;   // this press only cancels
      } else if (!camOk) {
        diningAuto.abort("camera lost");
      }
    }

    // ---- driver inputs (ignored while the auto runs) ----
    int armMv = 0, fjMv = 0;
    if (!diningAuto.running()) {
      const int dIdx = pressed[BUP] ? BUP : pressed[BDN] ? BDN : pressed[BLT] ? BLT : pressed[BRT] ? BRT : -1;
      if (held[BY]) {                                         // Y + D-pad LEFT / RIGHT: start the auto
        if (dIdx == BLT || dIdx == BRT) {
          if (!camOk) warn("NO CAMERA");
          else {
            const int dir = dIdx == BLT ? +1 : -1;
            diningAuto.start(dir);
            autoStartMs = pros::millis();
            say(dir > 0 ? "AUTO search L" : "AUTO search R");
          }
        }
      } else if (dIdx >= 0) {                                 // D-pad alone: claw
        if (dIdx == BLT) { claw(cfg::CLAW_OPEN, "open"); say("Claw open"); }
        if (dIdx == BRT) { claw(cfg::CLAW_CLOSED, "closed"); say("Claw closed"); }
        if (dIdx == BUP) { claw(cfg::CLAW_FINGER_UP, "finger up"); say("Finger up"); }
        if (dIdx == BDN) { claw(cfg::CLAW_FINGER_DOWN, "finger down"); say("Finger down"); }
      }
      const int armIn = (held[BL1] && !held[BL2]) ? 1 : (held[BL2] && !held[BL1]) ? -1 : 0;   // both = stop
      const int fjIn  = (held[BR1] && !held[BR2]) ? 1 : (held[BR2] && !held[BR1]) ? -1 : 0;
      armMv = armIn * cfg::ARM_MV;
      fjMv = fjIn * cfg::FLAPJACK_MV;
    }

    // ---- auto step (camera + motion model; no odometry, no switches) ----
    const bool placing = diningAuto.state() == AutoState::PLACE;
    bool placeDone = false;
    if (placing) placeDone = placeHook(!wasPlacing, armMv);
    wasPlacing = placing;
    AutoOutput out = diningAuto.step(dt, newFrame ? &tags : nullptr, placeDone);
    if (diningAuto.running()) setDrive(out.leftMv, out.rightMv);   // hands off the sticks!
    else driverDrive();
    if (autoWasRunning && !diningAuto.running()) {                 // auto just ended
      const auto& t = diningAuto.telemetry();
      if (t.state == AutoState::DONE) { say("Auto done"); liftUntil = pros::millis() + PLACE_UP_MS; }   // backed out: lift
      else if (std::strcmp(t.abortReason, "driver cancelled") == 0) say("Auto cancelled");
      else { say("Auto stopped"); warn(t.abortReason, 5000); }
    }
    autoWasRunning = diningAuto.running();
    if (pros::millis() < liftUntil && armMv == 0) armMv = cfg::ARM_MV;   // timed lift after the back-out
    armMotor.move_voltage(armMv);
    flapjackMotor.move_voltage(fjMv);

    // ---- brain screen ----
    if (loop % 10 == 0) {
      const auto& t = diningAuto.telemetry();
      pros::screen::print(pros::E_TEXT_MEDIUM, 2, "camera %-10s  tags in view %d      ", camOk ? "OK" : "NOT FOUND", (int)tags.size());
      pros::screen::print(pros::E_TEXT_MEDIUM, 3, "auto %-9s sig %5.2f  ex %6.1f ey %6.1f   ", stateName(t.state), t.sigma, t.ex, t.ey);
      if (t.state == AutoState::ABORT) pros::screen::print(pros::E_TEXT_MEDIUM, 4, "abort: %-30s", t.abortReason);
    }
    // ---- controller: one line per 50 ms ----
    if (warnText[0] && pros::millis() > warnUntil) warnText[0] = 0;
    switch (loop % 15) {
      case 0:  master.print(0, 0, "%-19s", line1); break;
      case 5:  master.print(1, 0, "%-19s", camOk ? "CAM OK" : "NO CAMERA"); break;
      case 10: master.print(2, 0, "%-19s", warnText[0] ? warnText : line3); break;
    }
    ++loop;
    pros::delay(cfg::LOOP_MS);
  }
}
