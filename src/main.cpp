// ir_test v5 -- LINKS 701 bench test for the two IR wheel encoders (BEST IR Sensor Kit + wheel decals) (PROS 4).
// Uses the MATCH program's config.hpp (ports, stripes, wheel size, IR_ANALOG) and the SAME edge counter
// (tracker/ir_counter.hpp), so what passes here is what the robot will count.
// Build: `pros c new ir_test`, replace src/main.cpp, copy the main robot's include/tracker/ into include/, `pros mu`,
// `pros terminal` for the CSV lines.
//
// PORTS (config.hpp)  G = LEFT receiver, H = LEFT emitter (HIGH) | E = RIGHT receiver, F = RIGHT emitter (HIGH)
//                     Smart 2 = left drive (reversed), Smart 1 = right drive
// CONTROLS
//   A        : receiver mode DIGITAL <-> ANALOG, live (starts as config.hpp IR_ANALOG)
//   X        : zero both counts -> turn ONE wheel exactly one revolution by hand: expect 2 x ENC_STRIPES (48) on
//              that side and 0 on the other
//   B        : forget the analog dark/light learning (re-learn the span)
//   Y (hold) : both wheels forward at TEST_MV -- ROBOT ON BLOCKS -- checks counting at speed (rates should match)
//   UP (hold): LEFT wheel only at TEST_MV      DOWN (hold): RIGHT wheel only (checks the sides are not swapped)
//   Left stick : slow arcade drive (40 %) for a floor test: drive a taped 60 in and compare "in" with the tape
//   RIGHT    : print the config.hpp lines for what you are using now
// PASS
//   * One hand revolution = 48 counts on that side only, several times in a row (+-1).
//   * UP moves only the LEFT count, DOWN only the RIGHT count.
//   * Y held: left / right edge rates within a few %.
//   * Floor: 60 in taped -> 59-61 in on both sides.
//   * DIGITAL raw never changes while a wheel turns, but ANALOG span is several hundred -> set IR_ANALOG = true.
#include "main.h"
#include <cmath>
#include <cstdio>
#include "tracker/config.hpp"
#include "tracker/ir_counter.hpp"

using namespace trk;
constexpr int TEST_MV = 4000;

static pros::Controller master(pros::E_CONTROLLER_MASTER);
static pros::Motor leftDrive(cfg::PORT_LEFT_DRIVE), rightDrive(cfg::PORT_RIGHT_DRIVE);
static pros::adi::Port rxL(cfg::ADI_IR_RECEIVER, cfg::IR_ANALOG ? pros::E_ADI_ANALOG_IN : pros::E_ADI_DIGITAL_IN);
static pros::adi::Port rxR(cfg::ADI_ENC_RIGHT_RX, cfg::IR_ANALOG ? pros::E_ADI_ANALOG_IN : pros::E_ADI_DIGITAL_IN);
static pros::adi::DigitalOut txL(cfg::ADI_IR_EMITTER, true), txR(cfg::ADI_IR_TX_RIGHT, true);

static EdgeCounter L, R;
static volatile int dirL = 1, dirR = 1;
static volatile bool modeChange = false, wantAnalog = cfg::IR_ANALOG;

static void pollTask() {                              // 1 ms, like the match program's encoder task
  while (true) {
    if (modeChange) {                                 // switch the port type here, between samples
      const auto c = wantAnalog ? pros::E_ADI_ANALOG_IN : pros::E_ADI_DIGITAL_IN;
      rxL.set_config(c); rxR.set_config(c);
      L.analog = R.analog = wantAnalog; L.resetLearning(); R.resetLearning();
      modeChange = false;
    }
    L.feed(rxL.get_value(), dirL);
    R.feed(rxR.get_value(), dirR);
    pros::delay(1);
  }
}

void initialize() {
  pros::screen::print(pros::E_TEXT_MEDIUM, 0, "LINKS 701 IR encoder test v5 (config.hpp ports, %d stripes, %.1f in wheel)",
                      cfg::ENC_STRIPES, cfg::WHEEL_DIAM_IN);
  leftDrive.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  rightDrive.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  static pros::Task t(pollTask, "ir-poll");
}
void disabled() {}
void competition_initialize() {}
void autonomous() {}

void opcontrol() {
  int loop = 0;
  long lastL = 0, lastR = 0;
  std::uint32_t lastRate = pros::millis();
  double rateL = 0, rateR = 0;
  const int perRev = 2 * cfg::ENC_STRIPES;
  while (true) {
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) { wantAnalog = !wantAnalog; modeChange = true; }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) { L.count = 0; R.count = 0; lastL = lastR = 0; }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) { L.resetLearning(); R.resetLearning(); }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT))
      std::printf("\n// ---- config.hpp (ir_test) ----\nconstexpr bool   IR_ANALOG           = %s;\n"
                  "// spans seen: L %d (%d..%d)  R %d (%d..%d)   counts/rev expected %d\n\n",
                  wantAnalog ? "true" : "false", L.span(), L.mn, L.mx, R.span(), R.mn, R.mx, perRev);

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

    if (pros::millis() - lastRate >= 500) {
      const double s = (pros::millis() - lastRate) / 1000.0;
      rateL = (L.count - lastL) / s; rateR = (R.count - lastR) / s;
      lastL = L.count; lastR = R.count; lastRate = pros::millis();
    }
    const bool analog = wantAnalog;
    if (loop % 10 == 0) {
      pros::screen::print(pros::E_TEXT_MEDIUM, 1, "mode %s (A)  X zero  B relearn  Y both  UP left  DOWN right  RIGHT print   ",
                          analog ? "ANALOG " : "DIGITAL");
      pros::screen::print(pros::E_TEXT_MEDIUM, 2, "LEFT  raw %4d  count %6ld  rev %6.2f  %7.1f in  %s   ", L.raw, L.count,
                          (double)L.count / perRev, L.count * cfg::ENC_IN_PER_EDGE, L.ready() ? "" : "LOW CONTRAST");
      pros::screen::print(pros::E_TEXT_MEDIUM, 3, "RIGHT raw %4d  count %6ld  rev %6.2f  %7.1f in  %s   ", R.raw, R.count,
                          (double)R.count / perRev, R.count * cfg::ENC_IN_PER_EDGE, R.ready() ? "" : "LOW CONTRAST");
      pros::screen::print(pros::E_TEXT_MEDIUM, 4, "rate L %6.1f  R %6.1f edges/s  diff %5.1f %%   (%.3f in per edge)   ",
                          rateL, rateR, (std::fabs(rateL) + std::fabs(rateR)) > 1 ? 200.0 * (rateL - rateR) / (std::fabs(rateL) + std::fabs(rateR)) : 0.0,
                          cfg::ENC_IN_PER_EDGE);
      if (analog) pros::screen::print(pros::E_TEXT_MEDIUM, 5, "analog span L %4d (%4d..%4d)  R %4d (%4d..%4d)  need %d   ",
                                      L.span(), L.mn, L.mx, R.span(), R.mn, R.mx, cfg::IR_MIN_SPAN);
      else pros::screen::print(pros::E_TEXT_MEDIUM, 5, "expect %d counts per wheel revolution; raw should flip 0/1      ", perRev);
      pros::screen::print(pros::E_TEXT_MEDIUM, 6, "drive L %5d mV  R %5d mV   config IR_ANALOG = %s      ", lmv, rmv,
                          cfg::IR_ANALOG ? "true" : "false");
      std::printf("IR,%lu,%s,%d,%ld,%d,%ld,%.1f,%.1f,%d,%d\n", (unsigned long)pros::millis(), analog ? "A" : "D", L.raw, L.count,
                  R.raw, R.count, rateL, rateR, lmv, rmv);
    }
    switch (loop % 15) {
      case 0:  master.print(0, 0, "%s L%5ld R%5ld  ", analog ? "AN" : "DG", L.count, R.count); break;
      case 5:  master.print(1, 0, "raw L%4d R%4d   ", L.raw, R.raw); break;
      case 10: master.print(2, 0, "rev L%5.2f R%5.2f ", (double)L.count / perRev, (double)R.count / perRev); break;
    }
    ++loop;
    pros::delay(10);
  }
}
