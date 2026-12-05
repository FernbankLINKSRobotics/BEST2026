// ir_test v5p (Dec 5 2026) -- LINKS 701 bench test for the two IR wheel encoders (BEST IR Sensor Kit + wheel decals) (PROS 4).
// Uses the MATCH program's config.hpp (ports, stripes, wheel size, IR_ANALOG) and the SAME edge counter
// (tracker/ir_counter.hpp), so what passes here is what the robot will count.
// Build: this folder is a complete PROS project (its own name + Brain slot, so it can't be confused with the match
// program): open it, `pros make clean`, `pros mu`. `pros terminal` for the CSV lines.
// The Brain's top line must say "IR TEST" -- if it talks about the camera you are running another program.
//
// PORTS (config.hpp)  G = LEFT receiver, H = LEFT emitter (HIGH) | E = RIGHT receiver, F = RIGHT emitter (HIGH)
//                     Smart 2 = left drive, Smart 1 = right drive (reversed)   (config.hpp, Dec 3 2026)
// v5n: the counter now ignores boundary flicker and never counts faster than the motor's free speed (43 RPM =
//      one edge per 29.07 ms). The poll task passes pros::millis() so those limits hold even if a poll runs late.
//      "flick" on screen = reading changes thrown away as too fast to be real (spot sitting on a stripe edge).
// CONTROLS
//   A        : receiver mode DIGITAL <-> ANALOG, live (starts as config.hpp IR_ANALOG)
//   X        : zero both counts (and flicker tallies) -> turn ONE wheel exactly one revolution by hand: expect
//              2 x ENC_STRIPES (48) on that side and 0 on the other
//   B        : forget the analog dark/light learning (re-learn the span)
//   Y (hold) : both wheels forward at TEST_MV -- ROBOT ON BLOCKS -- checks counting at speed (rates should match)
//   UP (hold): LEFT wheel only at TEST_MV      DOWN (hold): RIGHT wheel only (checks the sides are not swapped)
//   Left stick : slow arcade drive (40 %) for a floor test: drive a taped 60 in and compare "in" with the tape
//                (axis 3 = forward/back, axis 4 = turn; drive direction is fixed in config.hpp ports only)
//   RIGHT    : print the config.hpp lines for what you are using now
//   LEFT (hold 1 s) : CAPTURE -- ROBOT ON BLOCKS. Runs both wheels through a fixed speed sequence, first with the
//              receivers in DIGITAL mode, then ANALOG, and records BOTH raw readings + the counter's counts every 1 ms.
//              Steps (each CAP_STEP_MS): 0 (still), +2000, +4000, +6000, +8000, -4000 mV. ~40 s total.
//              Writes /usd/ir_cap_<ms>.csv to the Brain's SD card (one file); without a card it prints the same CSV
//              to the terminal afterwards: run `pros terminal > ir_capture.txt` BEFORE starting.
//              Any button during the run stops the wheels and aborts (nothing is saved). Upload the file for analysis.
//              CSV: mode,step,cmd_mv,t_ms,rawL,rawR,countL,countR,flickL,flickR
// PASS
//   * One hand revolution = 48 counts on that side only, several times in a row (+-1).
//   * UP moves only the LEFT count, DOWN only the RIGHT count.
//   * Y held: left / right edge rates within a few %, and never above IR_MAX_WHEEL_RPM x 48 / 60 (~34 edges/s).
//   * Floor: 60 in taped -> 59-61 in on both sides.
//   * Parked with a spot on a stripe edge: count must NOT creep (flick may rise -- that is the filter working).
//   * DIGITAL raw never changes while a wheel turns, but ANALOG span is several hundred -> set IR_ANALOG = true.
#include "main.h"
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdint>
#include <new>
#include "tracker/config.hpp"
#include "tracker/ir_counter.hpp"

using namespace trk;
constexpr int TEST_MV = 4000;

static pros::Controller master(pros::E_CONTROLLER_MASTER);
static pros::Motor leftDrive(cfg::PORT_LEFT_DRIVE), rightDrive(cfg::PORT_RIGHT_DRIVE);
// v5p (Dec 5 2026): the 3-wire ports are created in initialize(), the same way the match program does it, NOT as
// global objects. As globals they were built before PROS had started the 3-wire ports, and the emitter "HIGH" never
// reached the right emitter (F): its LED stayed dark in ir_test but lit in the match program, so the right receiver
// saw nothing and every ir_test capture showed the right side "dead". The emitters are also set HIGH again every
// 100 ms, and the screen shows what was sent.
static pros::adi::Port* rxLp = nullptr;
static pros::adi::Port* rxRp = nullptr;
static pros::adi::DigitalOut* txL = nullptr;
static pros::adi::DigitalOut* txR = nullptr;
static int txLrc = 0, txRrc = 0;                      // last set_value() result (PROS_ERR = rejected)
static void emittersOn() {
  txLrc = txL->set_value(true);
  txRrc = txR->set_value(true);
}

static EdgeCounter L, R;

// ---------------- capture (LEFT held 1 s) ----------------
constexpr int CAP_STEP_MS = 3000;
constexpr int CAP_STEPS = 6;
static const int CAP_MV[CAP_STEPS] = {0, 2000, 4000, 6000, 8000, -4000};
struct CapRow { std::uint32_t t; std::int16_t rawL, rawR; std::int32_t cntL, cntR, flkL, flkR; };
constexpr int CAP_MAX = 2 * CAP_STEPS * (CAP_STEP_MS + 200);
static CapRow* capBuf = nullptr;               // allocated on first use (~1.5 MB)
static volatile int capN = 0;
static volatile bool capOn = false;
struct CapSeg { int start, end, mode, step, mv; };
static CapSeg capSeg[2 * CAP_STEPS];
static int capSegN = 0;
static volatile int dirL = 1, dirR = 1;
static volatile bool modeChange = false, wantAnalog = cfg::IR_ANALOG;

static void pollTask() {                              // 1 ms, like the match program's encoder task
  while (true) {
    if (modeChange) {                                 // switch the port type here, between samples
      const auto c = wantAnalog ? pros::E_ADI_ANALOG_IN : pros::E_ADI_DIGITAL_IN;
      rxLp->set_config(c); rxRp->set_config(c);
      L.analog = R.analog = wantAnalog; L.resetLearning(); R.resetLearning();
      modeChange = false;
    }
    const long now = (long)pros::millis();            // real time: delay(1) can stretch
    L.feed(rxLp->get_value(), dirL, now);
    R.feed(rxRp->get_value(), dirR, now);
    if (capOn && capBuf && capN < CAP_MAX) {
      CapRow& r = capBuf[capN];
      r.t = (std::uint32_t)now; r.rawL = (std::int16_t)L.raw; r.rawR = (std::int16_t)R.raw;
      r.cntL = (std::int32_t)L.count; r.cntR = (std::int32_t)R.count; r.flkL = (std::int32_t)L.flicker; r.flkR = (std::int32_t)R.flicker;
      capN = capN + 1;
    }
    pros::delay(1);
  }
}

static void titleLine() {
  pros::screen::print(pros::E_TEXT_MEDIUM, 0, "IR TEST v5p  drive L %d R %d  IR rx L %c R %c  %d stripes %.1f in  max %.0f rpm   ",
                      cfg::PORT_LEFT_DRIVE, cfg::PORT_RIGHT_DRIVE, cfg::ADI_IR_RECEIVER, cfg::ADI_ENC_RIGHT_RX,
                      cfg::ENC_STRIPES, cfg::WHEEL_DIAM_IN, cfg::IR_MAX_WHEEL_RPM);
}

void initialize() {
  pros::screen::erase();
  titleLine();
  leftDrive.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  rightDrive.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  const auto rxMode = cfg::IR_ANALOG ? pros::E_ADI_ANALOG_IN : pros::E_ADI_DIGITAL_IN;
  txL = new pros::adi::DigitalOut(cfg::ADI_IR_EMITTER, true);     // emitters first (as the match program)
  txR = new pros::adi::DigitalOut(cfg::ADI_IR_TX_RIGHT, true);
  rxLp = new pros::adi::Port(cfg::ADI_IR_RECEIVER, rxMode);
  rxRp = new pros::adi::Port(cfg::ADI_ENC_RIGHT_RX, rxMode);
  emittersOn();
  static pros::Task t(pollTask, "ir-poll");
}
void disabled() {}
void competition_initialize() {}
void autonomous() {}

static bool anyButton() {
  static const pros::controller_digital_e_t B[] = {pros::E_CONTROLLER_DIGITAL_A, pros::E_CONTROLLER_DIGITAL_B,
    pros::E_CONTROLLER_DIGITAL_X, pros::E_CONTROLLER_DIGITAL_Y, pros::E_CONTROLLER_DIGITAL_UP, pros::E_CONTROLLER_DIGITAL_DOWN,
    pros::E_CONTROLLER_DIGITAL_LEFT, pros::E_CONTROLLER_DIGITAL_RIGHT, pros::E_CONTROLLER_DIGITAL_L1,
    pros::E_CONTROLLER_DIGITAL_L2, pros::E_CONTROLLER_DIGITAL_R1, pros::E_CONTROLLER_DIGITAL_R2};
  for (auto b : B) if (master.get_digital_new_press(b)) return true;
  return false;
}
static void setMode(bool analog) {               // switch both receivers (done between samples by the poll task)
  wantAnalog = analog; modeChange = true;
  while (modeChange) pros::delay(1);
}
// Runs the whole sequence. Returns false if aborted.
static bool runCapture() {
  if (!capBuf) capBuf = new (std::nothrow) CapRow[CAP_MAX];
  if (!capBuf) { pros::screen::print(pros::E_TEXT_MEDIUM, 7, "CAPTURE: out of memory                     "); return false; }
  const bool startAnalog = wantAnalog;
  capN = 0; capSegN = 0;
  while (anyButton()) {}                          // flush presses
  for (int m = 0; m < 2; ++m) {
    setMode(m == 1);
    L.count = 0; R.count = 0; L.flicker = 0; R.flicker = 0;
    for (int k = 0; k < CAP_STEPS; ++k) {
      const int mv = CAP_MV[k];
      dirL = mv < 0 ? -1 : 1; dirR = dirL;
      leftDrive.move_voltage(mv); rightDrive.move_voltage(mv);
      pros::delay(200);                           // let the wheels get up to speed (not recorded)
      CapSeg& g = capSeg[capSegN++];
      g.start = capN; g.mode = m; g.step = k; g.mv = mv;
      capOn = true;
      const std::uint32_t t0 = pros::millis();
      while (pros::millis() - t0 < (std::uint32_t)CAP_STEP_MS) {
        if (anyButton()) {
          capOn = false; leftDrive.move_voltage(0); rightDrive.move_voltage(0); setMode(startAnalog);
          pros::screen::print(pros::E_TEXT_MEDIUM, 7, "CAPTURE ABORTED (button)                    ");
          master.print(2, 0, "CAPTURE ABORTED    ");
          return false;
        }
        if ((pros::millis() - t0) % 500 < 10)
          pros::screen::print(pros::E_TEXT_MEDIUM, 7, "CAPTURE %s step %d/%d  %+5d mV  rows %d     ", m ? "ANALOG " : "DIGITAL",
                              k + 1, CAP_STEPS, mv, (int)capN);
        pros::delay(10);
      }
      capOn = false;
      g.end = capN;
    }
  }
  leftDrive.move_voltage(0); rightDrive.move_voltage(0);
  setMode(startAnalog);
  return true;
}
static FILE* capFile = nullptr;
static void out(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void out(const char* fmt, ...) {          // to the SD file, or the terminal when there is no card
  va_list ap; va_start(ap, fmt);
  if (capFile) std::vfprintf(capFile, fmt, ap); else std::vprintf(fmt, ap);
  va_end(ap);
}
static void writeCapture() {
  char name[40];
  std::snprintf(name, sizeof name, "/usd/ir_cap_%lu.csv", (unsigned long)pros::millis());
  FILE* f = pros::usd::is_installed() ? std::fopen(name, "w") : nullptr;
  capFile = f;
  if (!f) std::printf("\n==== IR CAPTURE BEGIN (no SD card: copy from here to IR CAPTURE END) ====\n");
  out("# ir_test v5p capture: ENC_STRIPES %d, WHEEL_DIAM_IN %.2f, IR_MAX_WHEEL_RPM %.1f, IR_MIN_EDGE_MS %.2f, IR_MIN_STABLE_MS %.2f, IR_MIN_SPAN %d, IR_ANALOG cfg %d\n",
      cfg::ENC_STRIPES, cfg::WHEEL_DIAM_IN, cfg::IR_MAX_WHEEL_RPM, cfg::IR_MIN_EDGE_MS, cfg::IR_MIN_STABLE_MS, cfg::IR_MIN_SPAN, (int)cfg::IR_ANALOG);
  out("mode,step,cmd_mv,t_ms,rawL,rawR,countL,countR,flickL,flickR\n");
  int lines = 0;
  for (int s = 0; s < capSegN; ++s) {
    const CapSeg& g = capSeg[s];
    for (int i = g.start; i < g.end; ++i) {
      const CapRow& r = capBuf[i];
      out("%c,%d,%d,%lu,%d,%d,%ld,%ld,%ld,%ld\n", g.mode ? 'A' : 'D', g.step, g.mv, (unsigned long)r.t, r.rawL, r.rawR,
          (long)r.cntL, (long)r.cntR, (long)r.flkL, (long)r.flkR);
      if (!f && (++lines % 200) == 0) pros::delay(20);   // terminal: don't overrun the USB link
    }
  }
  if (f) {
    std::fclose(f); capFile = nullptr;
    pros::screen::print(pros::E_TEXT_MEDIUM, 7, "CAPTURE SAVED %s (%d rows)        ", name, (int)capN);
    master.print(2, 0, "SAVED SD %5d rows ", (int)capN);
  } else {
    std::printf("==== IR CAPTURE END ====\n");
    pros::screen::print(pros::E_TEXT_MEDIUM, 7, "CAPTURE sent to terminal (%d rows), no SD card  ", (int)capN);
    master.print(2, 0, "SENT TERM %5d rows", (int)capN);
  }
}

void opcontrol() {
  int loop = 0;
  long lastL = 0, lastR = 0;
  std::uint32_t lastRate = pros::millis();
  double rateL = 0, rateR = 0;
  const int perRev = 2 * cfg::ENC_STRIPES;
  const double maxRate = cfg::IR_MAX_WHEEL_RPM * cfg::IR_EDGES_PER_REV / 60.0;   // edges/s at free speed
  std::uint32_t leftT0 = 0;
  while (true) {
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT)) {      // LEFT held 1 s -> capture
      if (leftT0 == 0) leftT0 = pros::millis();
      else if (pros::millis() - leftT0 >= 1000) {
        leftT0 = 0;
        master.print(2, 0, "CAPTURE: on blocks!");
        if (runCapture()) writeCapture();
        lastL = L.count; lastR = R.count; lastRate = pros::millis();
        continue;
      }
    } else leftT0 = 0;
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) { wantAnalog = !wantAnalog; modeChange = true; }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
      L.count = 0; R.count = 0; L.flicker = 0; R.flicker = 0; lastL = lastR = 0;
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) { L.resetLearning(); R.resetLearning(); }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT))
      std::printf("\n// ---- config.hpp (ir_test) ----\nconstexpr bool   IR_ANALOG           = %s;\n"
                  "// spans seen: L %d (%d..%d)  R %d (%d..%d)   counts/rev expected %d   flicker L %ld R %ld\n\n",
                  wantAnalog ? "true" : "false", L.span(), L.mn, L.mx, R.span(), R.mn, R.mx, perRev, L.flicker, R.flicker);

    int lmv = 0, rmv = 0;
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) lmv = rmv = TEST_MV;
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) lmv = TEST_MV;
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) rmv = TEST_MV;
    else {
      const double f = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y) / 127.0 * 0.4;
      const double t = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X) / 127.0 * 0.4;
      lmv = static_cast<int>((f + t) * cfg::MC55_MAX_MV); rmv = static_cast<int>((f - t) * cfg::MC55_MAX_MV);
    }
    leftDrive.move_voltage(lmv); rightDrive.move_voltage(rmv);
    if (lmv != 0) dirL = lmv < 0 ? -1 : 1;            // single channel: direction from the command (hand-turned = +)
    if (rmv != 0) dirR = rmv < 0 ? -1 : 1;

    if (loop % 10 == 0) emittersOn();                 // keep both emitters HIGH (LEDs on)
    if (pros::millis() - lastRate >= 500) {
      const double s = (pros::millis() - lastRate) / 1000.0;
      rateL = (L.count - lastL) / s; rateR = (R.count - lastR) / s;
      lastL = L.count; lastR = R.count; lastRate = pros::millis();
    }
    const bool analog = wantAnalog;
    if (loop % 10 == 0) {
      titleLine();
      pros::screen::print(pros::E_TEXT_MEDIUM, 1, "mode %s (A)  X zero  B relearn  Y both  UP left  DOWN right  RIGHT print   ",
                          analog ? "ANALOG " : "DIGITAL");
      pros::screen::print(pros::E_TEXT_MEDIUM, 2, "LEFT  raw %4d  count %6ld  rev %6.2f  %7.1f in  flick %5ld  %s   ", L.raw, L.count,
                          (double)L.count / perRev, L.count * cfg::ENC_IN_PER_EDGE, L.flicker, L.ready() ? "" : "LOW CONTRAST");
      pros::screen::print(pros::E_TEXT_MEDIUM, 3, "RIGHT raw %4d  count %6ld  rev %6.2f  %7.1f in  flick %5ld  %s   ", R.raw, R.count,
                          (double)R.count / perRev, R.count * cfg::ENC_IN_PER_EDGE, R.flicker, R.ready() ? "" : "LOW CONTRAST");
      pros::screen::print(pros::E_TEXT_MEDIUM, 4, "rate L %6.1f  R %6.1f edges/s (max %.1f)  diff %5.1f %%  (%.3f in/edge)   ",
                          rateL, rateR, maxRate,
                          (std::fabs(rateL) + std::fabs(rateR)) > 1 ? 200.0 * (rateL - rateR) / (std::fabs(rateL) + std::fabs(rateR)) : 0.0,
                          cfg::ENC_IN_PER_EDGE);
      if (analog) pros::screen::print(pros::E_TEXT_MEDIUM, 5, "analog span L %4d (%4d..%4d)  R %4d (%4d..%4d)  need %d   ",
                                      L.span(), L.mn, L.mx, R.span(), R.mn, R.mx, cfg::IR_MIN_SPAN);
      else pros::screen::print(pros::E_TEXT_MEDIUM, 5, "expect %d counts per wheel revolution; raw should flip 0/1      ", perRev);
      pros::screen::print(pros::E_TEXT_MEDIUM, 6, "drive L %5d mV  R %5d mV  IR_ANALOG %s  emit %c=%s %c=%s   ", lmv, rmv,
                          cfg::IR_ANALOG ? "true" : "false", cfg::ADI_IR_EMITTER, txLrc == PROS_ERR ? "ERR" : "ON",
                          cfg::ADI_IR_TX_RIGHT, txRrc == PROS_ERR ? "ERR" : "ON");
      // CSV: same first 10 columns as v5m, flicker L/R appended at the end
      std::printf("IR,%lu,%s,%d,%ld,%d,%ld,%.1f,%.1f,%d,%d,%ld,%ld\n", (unsigned long)pros::millis(), analog ? "A" : "D", L.raw, L.count,
                  R.raw, R.count, rateL, rateR, lmv, rmv, L.flicker, R.flicker);
    }
    switch (loop % 15) {
      case 0:  master.print(0, 0, "IR%s L%5ld R%5ld ", analog ? "A" : "D", L.count, R.count); break;   // "IR" = this program
      case 5:  master.print(1, 0, "raw L%4d R%4d   ", L.raw, R.raw); break;
      case 10: master.print(2, 0, "rev L%5.2f R%5.2f ", (double)L.count / perRev, (double)R.count / perRev); break;
    }
    ++loop;
    pros::delay(10);
  }
}
