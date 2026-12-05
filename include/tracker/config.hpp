// =====================================================================
//  config.hpp  --  EVERY number you are expected to change lives here.
//  LINKS BEST Team 701 -- Byte to Bite Dining Room tracker
//  Units: inches, seconds, radians (unless the name says _deg / _mV / _ms)
//  Robot frame: X = forward, Y = left, Z = up. Origin = on the floor,
//               directly below the midpoint of the two drive wheels.
// =====================================================================
#pragma once
#include <cstdint>

namespace cfg {

// ---------------- Smart Ports (1-21) ----------------
// Negative port number = reversed motor (PROS 4 convention).
// ORIGINAL ports, confirmed Dec 3 2026 with the Brain's built-in Drive program: port 1 = LEFT wheel (reversed),
// port 2 = RIGHT wheel. Fixing directions here fixes driver control, the autonomous steering
// AND the IR encoder direction signs. (Swapping sticks in main.cpp would only hide a port error.)
// The Brain screen's top line shows these numbers and the build: if it does not say the build you just
// uploaded, the Brain is running an OLD program (wrong slot / upload failed) -- nothing here will matter.
// Bottom line shows the sticks and the drive command: left stick UP must give L and R both +.
constexpr int PORT_LEFT_DRIVE  = 2;    // port 2 -> LEFT wheel
constexpr int PORT_RIGHT_DRIVE = -1;   // port 1 -> RIGHT wheel (reversed)
constexpr int PORT_ARM         = 4;    // MC55 -> main 4-bar arm motor
constexpr int PORT_FLAPJACK    = -5;   // MC55 -> FlapJack end (wrist) motor. REVERSED (Dec 5 2026): + volts must RAISE
                                       //   the tip (pot raw rises). With +5, R1 lowered the tip, so the soft limits
                                       //   blocked the wrong button at each stop and the hold loop pushed the wrong way.
constexpr int PORT_AIVISION    = 10;   // AI Vision Sensor

// ---------------- 3-wire ports (A-H) ----------------
constexpr char ADI_ARM_POT     = 'A';  // potentiometer on AXLE 2 (arm angle), geared 1:1 (16T-16T)
constexpr char ADI_FJ_POT      = 'B';  // potentiometer on AXLE 3 (FlapJack angle), geared 1:1 (16T-16T)
constexpr char ADI_CLAW_SERVO  = 'D';  // claw / hook servo at the end of the FlapJack
constexpr char ADI_IR_RX_RIGHT = 'E';  // RIGHT wheel IR receiver (encoder input)
constexpr char ADI_IR_TX_RIGHT = 'F';  // RIGHT wheel IR emitter, driven HIGH = on
constexpr char ADI_IR_RECEIVER = 'G';  // LEFT wheel IR receiver (encoder input)
constexpr char ADI_IR_EMITTER  = 'H';  // LEFT wheel IR emitter, driven HIGH = on
// C is the only free port (plate switch). The whisker / bumper switches would need the
// kit's 3-wire expander on a Smart Port if you ever enable them.

// ---------------- DRIVER CONTROLS: layout v3 (Best_2026_Controller_Controls_v3.xlsx = LINKS_701_Driver_Cheat_Sheet_v3) ----------------
// PLUS (Dec 4 2026, not on the v3 sheet): L1 + L2 + R1 + R2 pressed together = ALL pot data bypassed (arm + FlapJack on
//      plain voltage, no presets, auto place timed) / pressed again = pots back on, joints hold where they are.
// Left stick  = full-speed one-stick arcade (axis 3 fwd/back, axis 4 turn). Has priority.
// Right stick = ~1/2-speed arcade (axis 2 / axis 1); ignored while the left stick is outside LEFT_PRIORITY_DB.
// L1/L2 arm up/down, R1/R2 FlapJack tip up/down (hold when released; any L/R press cancels a running preset).
// D-pad ALONE (no face button held at the press) = claw: LEFT open, RIGHT closed, UP finger up, DOWN finger down.
// B = presets: B+L1/L2 next arm setpoint above/below, B+R1/R2 next FlapJack angle, B+Dup PLATE CARRY,
//     B+Ddown PLATE CHECK.   A = pickup heights: A+Dup DOOR OPEN, A+Dleft TOP 3 BREAD, A+Dright MEAT LEVEL 2,
//     A+Ddown LEVEL 1.   Y+Dleft / Y+Dright start the Dining Room auto (left / right search).
// FLAPJACK-ONLY (Dec 5 2026, not on the v3 sheet): Y+Dup FJ to +15 deg, Y+Ddown FJ to 0 deg (level). The arm is not
//     touched (it keeps holding / moving to its own target); the angle is clamped to the stops for where the arm is.
// X = pre-match: while X is held, A+D-pad and B+D-pad macros are blocked. STOW = A+X+B+Dup+Ddown held 0.5 s.
// Auto: any NEW button press from 1 s after the start cancels it (driver takes over).
// L1+L2+R1+R2 together: both potentiometers OFF (arm / FlapJack on plain voltage) / back ON. Works any time.
constexpr int    ARM_MV      = 6000;      // manual fallback (pot unplugged / USE_*_POT false)
constexpr int    FLAPJACK_MV = 5000;
constexpr int    LEFT_PRIORITY_DB  = 15;    // left stick beyond this (of 127) -> right stick ignored
constexpr double RIGHT_STICK_SCALE = 0.5;   // slow drive on the right stick
constexpr double SETPOINT_MIN_STEP_DEG = 3.0;   // B+L/R stepping skips a setpoint closer than this
constexpr double FJ_ONLY_UP_DEG   = 15.0;   // Y+Dup:   FlapJack-only preset (ground angle, arm untouched)
constexpr double FJ_ONLY_DOWN_DEG = 0.0;    // Y+Ddown: FlapJack-only preset (level)
constexpr int    STOW_HOLD_MS      = 500;   // all five stow buttons held this long
constexpr int    AUTO_CANCEL_GRACE_MS = 1000;   // new presses are ignored for this long after the auto starts
constexpr double FJ_SETPOINTS_DEG[7] = {-90, -45, -15, 0, 15, 45, 90};   // B+R1/R2 (angle to the ground)

// ---------------- ARM + FLAPJACK POTENTIOMETERS (SET 4: competition re-measure Dec 5 2026, handwritten sheet IMG_4019) ----------------
// Set 4 replaces set 3 (Dec 4). Every reading moved: arm +114..+141 counts, FlapJack about -150. Points marked
// ESTIMATE were NOT on the sheet: they are the set-3 values moved by the same shift / converted by angle (re-measure
// with pot_test when there is time). ARM: the full-bottom reading would now be ~4155, PAST the pot's end (4095): the
// arm pot pins at 4095 about 72 deg below level, so the arm's lower soft limit is now ~-71.8 deg (was -75.3).
// FLAPJACK: fork straight down with the arm level pins the pot (END = 10): the fork can only reach about -78 deg
// there (pot end + 4 deg margin) -- DOOR OPEN's -90 gets clamped.
// Raw -> degrees is a PIECEWISE-LINEAR table through measured points (arm ~16.2 counts/deg above level, ~19.0 below;
// FlapJack ~16.2 above level, ~14.4 below). Points sorted by RAW (ascending); beyond the ends the end segments extend.
// GEAR PLAY: at arm level the arm pot could be moved ~67 counts (~4 deg) without the arm moving (Nov 28). The ARM pot
// now has a RUBBER BAND that takes the play up one way -- but the band goes slack and REVERSES its pull at arm raw
// ARM_BAND_FLIP_RAW (~15.7 deg): above that angle the gear rests on one tooth face, below it on the other, and close
// to it the pot gear floats in the play. Do not park the arm there (TOP 3 BREAD at 15 deg is right next to it).
// The FlapJack pot has no band (~16 counts, ~1 deg of play). In code: CAMCHECK and the auto-cal poses are always
// approached from ABOVE so the play is taken up the same way.
// SLIPPED POT? Measure only the LEVEL reading again and put (new - old) in *_RAW_SHIFT: every table below moves with it.
constexpr bool USE_ARM_POT = true;
constexpr bool USE_FJ_POT  = true;     // the Consumable Kit lists ONE pot -- confirm a second is allowed
// Driver: L1 + L2 + R1 + R2 pressed together switches BOTH pots off (arm / FlapJack on plain voltage, like an
// unplugged pot) and on again. The controller shows "POTS OFF".
constexpr double ARM_RAW_SHIFT = 0.0;  // re-zero after a slip: (new level reading) - 2721.5
constexpr double FJ_RAW_SHIFT  = 0.0;  // re-zero after a slip: (new level reading, arm level) - 1190.5
constexpr int    ARM_CAL_N = 3;
constexpr double ARM_CAL_RAW[ARM_CAL_N] = {1240.5, 2721.5, 4155.5};   // arm straight UP 1240-41 | LEVEL 2721-22 |
                                                                      //   full bottom ESTIMATE (set-3 slope 19.0/deg)
constexpr double ARM_CAL_DEG[ARM_CAL_N] = {90.0,   0.0,    -75.5};    //   (raising the arm LOWERS the raw value;
                                                                      //    -75.5 = CAD angle with the fork on the floor)
constexpr double ARM_BAND_FLIP_RAW = 2230.0;  // ESTIMATE: set-3 flip (2326 = 15.7 deg) moved to the new table -- RE-MEASURE
// The FlapJack pot reads the fork's angle to the GROUND (it does not follow the arm). Measured with the ARM LEVEL:
constexpr int    FJ_CAL_N = 3;
constexpr double FJ_CAL_RAW[FJ_CAL_N] = {-109.0, 1190.5, 2617.5};     // fork straight DOWN ESTIMATE (pinned: END 10;
                                                                      //   set-3 slope 14.44/deg) | LEVEL 1190-91 | UP 2617-18
constexpr double FJ_CAL_DEG[FJ_CAL_N] = {-90.0, 0.0,    90.0};        //   (raising the fork tip RAISES the raw value)
constexpr bool   FJ_POT_RELATIVE_TO_ARM = false;   // false: pot = ground angle (measured). true = old assumption.
// The same fork angle reads higher the higher the arm is (fork level: 1257.5 at arm bottom, 1339.5 level,
// 1470.5 arm up, 1760 arm full back; fork straight up: 2794.5 level, 2933.5 arm up). That SHIFT (counts) is taken
// off before the table above is used, blended by arm position:
constexpr int    FJ_SHIFT_N = 4;
constexpr double FJ_SHIFT_ARM_RAW[FJ_SHIFT_N] = {25.0,  1240.5, 2721.5, 4085.0};   // arm full back | up | level | bottom
constexpr double FJ_SHIFT_COUNTS[FJ_SHIFT_N]  = {213.0, 109.5,  0.0,    -82.0};    // set 4: back = fork UP 2830.5 - 2617.5;
                                                                                   // up = fork-level 105 / fork-up 114 avg;
                                                                                   // bottom ESTIMATE (set 3, not re-measured)
// The pots read 10 .. 4095 end to end. At either end the reading STOPS changing, so the angle beyond it is unknown:
// the code never pushes a joint further into a pinned end (POT_END_COUNTS from it).
constexpr int    POT_RAW_MIN = 10, POT_RAW_MAX = 4095;
constexpr int    POT_END_COUNTS = 3;          // within this of an end = "pinned"
// Pot health: a connected pot never reads below 10, so < POT_FAULT_LO = unplugged / broken wire. (4095 can be a real
// position, so the top end cannot be used as a fault.)
constexpr int    POT_FAULT_LO = 5, POT_FAULT_HI = 4095;
// NOTE (set 4): the arm uses raw 25 .. 4095 -- it now runs INTO the pot's top end before full bottom. Re-check after any rebuild.
// ARM limits, in raw counts (converted below). Stow = all the way back.
constexpr int    ARM_RAW_LIMIT_BACK = 27;     // set 4: full back reads 25: stop 2 counts short of it
constexpr int    ARM_RAW_STOW       = 35;     // stow target: just short of that stop
constexpr int    ARM_RAW_LIMIT_DOWN = 4085;   // set 4: the pot pins at 4095 before the arm reaches bottom -> stop at 4085
                                              //   (~-71.8 deg). If the arm needs to go lower, re-mesh the arm pot gear.
constexpr int    ARM_RAW_START      = 481;    // set 4: start position in the 24 in cube ("A DOWN" 481-482)
// FLAPJACK stops depend on where the arm is (the fork hits the brace / the floor / the pot's end). Raw stops at five
// arm positions (sorted from arm full BACK to arm full BOTTOM); the code turns them into ground-angle limits and
// blends between them by arm angle. MEASURED Dec 2026: start (brace 1142.5, other way pins the pot at 4095), arm up
// (fork back pins the pot: soft stop at the guard), bottom (fork pressed on the floor 1257.5). Arm full back: the fork
// was measured LEVEL there (1760), so its stop is at least that low -- 1700 (= level less the 4 deg margin) until
// measured (the Nov 28 stop converted to +25 deg, which contradicts that reading). CONVERTED from the Nov 28 stops by
// angle (re-measure with pot_test): up LO, level HI, bottom HI.
constexpr int    FJ_LIM_N = 5;
// SET 4 (Dec 5): back LO = fork down till H-plate 1767-68; START LO 1126-27 (sheet says "F LEVEL" at "A DOWN": taken as
// the fork resting on the brace, like set 3's 1142.5) and HI = fork up until the H-bar 2015-16; arm up LO = fork forward
// down to the H-plate 303-04, HI = fork level backwards pins the pot (4095 -> guard 4080); level LO = pot END (10 ->
// guard 13). ESTIMATES (not on the sheet): back HI (guard), level HI and both bottom stops (set 3 converted by angle).
constexpr double FJ_LIM_ARM_RAW[FJ_LIM_N] = {25.0,   481.5,  1240.5, 2721.5, 4085.0};   // full back | START | up | level | bottom
constexpr double FJ_LIM_LO_RAW[FJ_LIM_N]  = {1767.5, 1126.5, 303.5,  13.0,   1108.5};   // H-plate | brace | H-plate |
                                                                                        //   pot end | floor (ESTIMATE)
constexpr double FJ_LIM_HI_RAW[FJ_LIM_N]  = {4080.0, 2617.5, 4080.0, 3268.0, 1979.0};   // guard (EST.) | START (see below) |
                                                                                        //   pot end | EST. | EST.
// START HI WIDENED Dec 5 2026: the measured H-bar stop (2015.5 = ~41 deg up, ~37 allowed) made the fork stop tilting up
// too early anywhere from arm ~110 to ~155 deg. 2617.5 = ~79 deg up (~75 allowed) is a driver request, NOT a measured
// stop: near the start pose the fork can now reach the H-bar -- go gently there. Measure the real stop and put it back.
constexpr double FJ_LIMIT_MARGIN_DEG = 4.0;   // stay this far inside a PHYSICAL stop (H-plate, brace, H-bar, floor)
constexpr double FJ_POT_END_MARGIN_DEG = 1.0; // Hot_Fix_v4: only this far inside a stop that is just the pot's END
                                              //   (raw at/below FJ_RAW_GUARD_LO or at/above FJ_RAW_GUARD_HI)
constexpr int    FJ_RAW_GUARD_LO = 13, FJ_RAW_GUARD_HI = 4080;   // never command the FJ pot past these (ends 10 / 4095)
constexpr int    FJ_RAW_START = 1335;         // ESTIMATE: set-3 1484 moved by the FlapJack level shift (-149) -- RE-MEASURE
// PROGRAM START: false = the arm and FlapJack stay UNPOWERED until the driver moves them (L1/L2/R1/R2), a macro or
// the auto -- nothing moves when the program runs. true = drive to the start position (ARM/FJ_RAW_START) at once.
constexpr bool   GO_TO_START_ON_RUN = false;

// raw -> degrees through a table (constexpr so limits / presets can be written as raw counts)
constexpr double potLerp(const double* r, const double* d, int n, double raw) {
  int i = 0;
  while (i < n - 2 && raw > r[i + 1]) ++i;
  return d[i] + (raw - r[i]) * (d[i + 1] - d[i]) / (r[i + 1] - r[i]);
}
constexpr double armRawToDeg(double raw) { return potLerp(ARM_CAL_RAW, ARM_CAL_DEG, ARM_CAL_N, raw - ARM_RAW_SHIFT); }
// FlapJack pot angle as measured with the arm LEVEL (no arm shift applied)
constexpr double fjRawToPotDeg(double raw) { return potLerp(FJ_CAL_RAW, FJ_CAL_DEG, FJ_CAL_N, raw - FJ_RAW_SHIFT); }
// Presets (degrees). ARM: 0 = level forward, +90 = up, >90 = folded back into the 24 in start cube.
// Driver macros (controls v2). Arm values marked TEACH come from the pot_test program.
constexpr double ARM_STOW_DEG        = armRawToDeg(ARM_RAW_STOW);  // A+X+B+Dup+Ddown: all the way back (~157.9), FJ level, claw open
constexpr double ARM_PLATE_CARRY_DEG = 0.0;   // B+Dup: arm parallel to the ground, FJ 0, claw closed (= auto start pose)
constexpr double ARM_PLATE_CHECK_DEG = -50.0; // B+Ddown: arm low, FJ +15, claw closed (fully down is now -75.3) (TEACH)
constexpr double FJ_PLATE_CHECK_DEG  = 15.0;
constexpr double ARM_DOOR_OPEN_DEG   = 35.0;  // A+Dup: above refrigerator height, FJ -90, claw closed   (TEACH)
constexpr double FJ_DOOR_OPEN_DEG    = -90.0;
constexpr double ARM_TOP3_BREAD_DEG  = 15.0;  // A+Dleft: top 3 grain, FJ 0, claw open                   (TEACH)
constexpr double ARM_MEAT_L2_DEG     = -10.0; // A+Dright: refrigerator level 2, FJ 0, claw open         (TEACH)
constexpr double ARM_LEVEL1_DEG      = -40.0; // A+Ddown: bottom level of grain box / refrigerator       (TEACH)
// Dining Room auto (not driver presets): carry low so the plate does not hide the tables, then place.
// The plate HANGS under the FlapJack by its PVC stem (see "PLATE HOLDER" below), so the arm stays near level.
// Defaults computed from that geometry (test/plate_test.cpp checks them); fine-tune with pot_test.
constexpr double ARM_AUTO_CARRY_DEG   = -8.2;  // plate bottom ~0.75 in above a table top                (TEACH)
constexpr double ARM_AUTO_PLACE_DEG   = -11.9; // plate bottom resting on the table top (3.625 in)       (TEACH)
constexpr double ARM_AUTO_RELEASE_DEG = -13.9; // fork ~0.4 in below the stem's cap -> robot backs out of it (TEACH)
constexpr double ARM_MIN_DEG = armRawToDeg(ARM_RAW_LIMIT_DOWN);   // soft limits from the raw stops: -75.3 ...
constexpr double ARM_MAX_DEG = armRawToDeg(ARM_RAW_LIMIT_BACK);   // ... +158.4 deg
constexpr double ARM_START_DEG = armRawToDeg(ARM_RAW_START);      // ~129.2 deg
constexpr double ARM_BAND_FLIP_DEG = armRawToDeg(ARM_BAND_FLIP_RAW);   // ~15.7 deg: arm pot rubber band slack here
constexpr double FJ_LEVEL_DEG   = 0.0;   // FlapJack ground angle that holds a plate flat
constexpr double FJ_MIN_DEG = -90.0, FJ_MAX_DEG = 130.0;        // overall ground-angle limits; the arm-dependent
                                                                 //   FJ_LIM_* stops above are applied on top
// Driver: L1/L2 move the ARM target, R1/R2 move the FLAPJACK target; both HOLD when you let go.
constexpr double ARM_RATE_DPS = 60.0;    // how fast holding L1/L2 moves the arm target
constexpr double FJ_RATE_DPS  = 60.0;
constexpr bool   FJ_AUTO_LEVEL = true;   // keep true (controls v2): the FJ holds its ground angle while the arm moves
// Position-control gains (mV): start low, raise KP until it holds without shaking.
constexpr double ARM_KP = 180.0, ARM_KD = 6.0, ARM_KG = 1200.0; constexpr int ARM_MAX_MV = 8000;
constexpr double FJ_KP  = 150.0, FJ_KD  = 4.0, FJ_KG  = 0.0;    constexpr int FJ_MAX_MV  = 6000;
constexpr double ARM_TOL_DEG = 2.0, FJ_TOL_DEG = 2.0;
// Claw servo absolute positions (-127..127), D-pad alone. TEACH on the robot.
constexpr int CLAW_OPEN        = -127;  // D-pad LEFT: fully open
constexpr int CLAW_CLOSED      = 60;    // D-pad RIGHT: fully closed
constexpr int CLAW_FINGER_UP   = 20;    // D-pad UP: slightly above one grain/protein height (releases the bottom piece)
constexpr int CLAW_FINGER_DOWN = 40;    // D-pad DOWN: one grain/protein height lower (holds the piece)
constexpr bool AUTO_SD_LOG = true;          // start SD-card logging automatically if a card is in the Brain
constexpr bool SYSID_MODE  = false;         // true = Y+Dleft / Y+Dright run the motion-model test (Exercise E5)
                                            //        INSTEAD of starting the autonomous routine

// ---------------- arcade drive ----------------
constexpr int    STICK_DEADBAND   = 8;      // ignore stick values smaller than this (out of 127)
constexpr double TURN_SCALE       = 0.75;   // turn sensitivity relative to forward
constexpr bool   SQUARED_INPUTS   = true;   // finer control near the center, full speed at the edge

// VEXcode limits MC55 voltage commands to +/-8 V. Keep the same cap until
// you have verified on the bench what the MC55 does above 8000 mV.
constexpr int MC55_MAX_MV = 8000;

// ---------------- Camera intrinsics ----------------
// Defaults derived from the VEX spec (74 deg H x 63 deg V, 320x240 px).
// REPLACE with values from the calibration procedure (Section 9).
constexpr double IMG_W = 320.0, IMG_H = 240.0;
constexpr double FX = 212.3;   // = 160 / tan(37.0 deg)
constexpr double FY = 195.8;   // = 120 / tan(31.5 deg)
constexpr double CX = 160.0;
constexpr double CY = 120.0;

// ---------------- Camera position (Nov 28 2026): RIGHT front corner, TAPE-MEASURED ----------------
// Students measured the lens from the FRONT-MIDDLE of the base plate (the CAD's PVC bumper is wrong; the base
// plate is right). These are only STARTING values: camera_test "A" (auto-calibration, autocal.hpp) solves the
// real position + angles from the arm markers and prints CAL_* lines to paste below. Measured numbers only
// need to be within ~1 in / ~10 deg for that to work.
constexpr int    CAM_SIDE        = -1;      // +1 = camera on the LEFT front corner, -1 = RIGHT front corner
constexpr double MEAS_LENS_UP_CM           = 49.4;  // floor -> middle of the aperture
constexpr double MEAS_LENS_BEHIND_FRONT_CM = 10.8;  // base-plate FRONT edge -> aperture, along the robot ("108" read as mm: CHECK)
constexpr double MEAS_LENS_OFF_CENTRE_CM   = 19.0;  // robot centreline -> aperture (sideways)
constexpr double BASE_FRONT_X_IN = 9.0;             // base-plate front edge ahead of the drive axle (CAD: 18 in plate centred on the axle)
// PITCH: + = tilted DOWN. Measured 48.8-49.0 deg off level.
constexpr double CAM_PITCH_DEG  = 48.9;
// YAW: + = turned LEFT (toward the robot's centre for the RIGHT camera). AIM 30 deg INWARD (Nov 28 study):
//   markers: 20-40 all show 12/12 at the check pose, but 15 already loses blocks -- 20 has only ~5 deg of margin,
//   30 has ~15. Sim (300 runs, both encoders): yaw 15/20/25/30/35/40 -> 240/285/288/295/284/282; camera knocked
//   3 deg outward + self-check: 187/262/288/292/292/289. Auto-calibration still measures the true value.
constexpr double CAM_YAW_LEFT_DEG  = -30.0;
constexpr double CAM_YAW_RIGHT_DEG = +30.0;
constexpr double CAM_ROLL_DEG   = 90.0;  // 90 = sensor sideways (portrait, 74 deg axis vertical); 0 = landscape.
                                         //   If auto-calibration will not converge, try -90 (cable on the other side).
// The tape-measured lens position is used (mirrored in Y if CAM_SIDE is switched).
constexpr bool   CAM_POS_MEASURED = true;
constexpr double CAM_X_MEAS_IN      = BASE_FRONT_X_IN - MEAS_LENS_BEHIND_FRONT_CM / 2.54;   // 4.75 in ahead of the drive axle
constexpr double CAM_Y_MEAS_IN      = CAM_SIDE * MEAS_LENS_OFF_CENTRE_CM / 2.54;            // -7.48 in (right)
constexpr double CAM_HEIGHT_MEAS_IN = MEAS_LENS_UP_CM / 2.54;                              // 19.45 in
// Old tee-plug mount model (lensFromMount in mount.hpp) -- only used if CAM_POS_MEASURED = false.
constexpr double TEE_X_IN        = 6.375;   // riser centre ahead of the drive axle (old CAD)
constexpr double TEE_Y_IN        = 6.6875;  // riser centre out from the centreline
constexpr double PLUG_RIM_Z_IN   = 18.9;
constexpr double PITCH_PIVOT_ABOVE_RIM_IN = 2.125;
constexpr double LENS_FWD_OF_PIVOT_IN = 1.65;
constexpr double LENS_UP_OF_PIVOT_IN  = 0.60;

// ---------------- AUTO-CALIBRATION RESULTS: one per corner (paste from camera_test "A" run on THAT corner) ----------------
// The camera moves to the other front corner depending on the quadrant. Calibrate it once on EACH corner and paste
// both blocks; after that switching corners = move the camera + change CAM_SIDE (nothing else).
// When valid, a block REPLACES the tape-measured position and the pitch / yaw / roll for that corner.
constexpr bool   CAL_RIGHT_VALID = false;
constexpr double CAL_RIGHT_X_IN = 0.0, CAL_RIGHT_Y_IN = 0.0, CAL_RIGHT_Z_IN = 0.0;
constexpr double CAL_RIGHT_PITCH_DEG = 0.0, CAL_RIGHT_YAW_DEG = 0.0, CAL_RIGHT_ROLL_DEG = 0.0;
constexpr bool   CAL_LEFT_VALID = false;
constexpr double CAL_LEFT_X_IN = 0.0, CAL_LEFT_Y_IN = 0.0, CAL_LEFT_Z_IN = 0.0;
constexpr double CAL_LEFT_PITCH_DEG = 0.0, CAL_LEFT_YAW_DEG = 0.0, CAL_LEFT_ROLL_DEG = 0.0;

// ---------------- Field (from Field.step / Aug 23 2026 drawings) ----------------
constexpr double TABLE_TAG_Z_IN       = 3.625; // table-top tag plane height
constexpr double TAG_QUAD_IN          = 4.25;  // white inner square = detection quad
constexpr double WALL_TAG_CENTER_Z_IN = 9.0;   // wall tag center height
constexpr double PLATE_DIAMETER_IN    = 10.5;  // Appendix E

// ---------------- ARM GEOMETRY (Arm.stl, Nov 28 2026: two 1/2 in arm plates + flat brace) ----------------
// Robot frame from the CAD: CAD -Y = forward, CAD +X = robot left, mm. Drive axle at CAD (0, 0), floor at Z 0.
constexpr double  ARM_PIVOT_X_IN = 8.482, ARM_PIVOT_Z_IN = 12.394;  // axle 2 (arm pivot, carries the arm gear)
constexpr double  FOREARM_LEN_IN = 11.75;             // axle 2 -> axle 3 (FlapJack) hole centres
constexpr double  ARM_PLATE_INNER_Y_IN = 2.875;       // inner faces of the two arm plates (+/-), 5.75 in apart
constexpr double  ARM_PLATE_OUTER_Y_IN = 3.375;       // outer faces (+/-)
constexpr double  ARM_BAR_HALF_IN = 1.0;              // the arm bar is 2.0 in wide, centred on the axle line
constexpr double  BRACE_S0_IN = 4.22, BRACE_S1_IN = 9.23;   // brace between the plates, along the arm from axle 2
constexpr double  BRACE_TOP_T_IN = 0.25;              // 1/2 in brace centred on the axle line -> top face 0.25 above it

// ---------------- ARM MARKERS: camera auto-calibration + match-start self-check ----------------
// No AprilTags on the robot (hub). Printed paper glued on = decal (hub, Nov 2026); rule 1.3.2.3.B lets decal
// colour be used functionally. Hub-confirmed colours: CYAN #00E5FF, MAGENTA #FF00A0, ORANGE #FF6600, VIOLET #7F00FF.
// THREE marker groups, all on the arm, all in the same 4 colours (no new colours needed: the colour ORDER of the
// new parts was chosen so two blocks of the same colour are always >= 32 px apart in the picture for yaw 15-30,
// pitch 45-53, arm -10..+10 -- the matcher lines the whole pattern up first, then needs only 14 px).
//  * OLD FOREARM DECALS (2, already glued): the 2.0 in 2x2 decals of 0.85 in squares, RIGHT-FACE decal on the RIGHT
//    plate's OUTER face, LEFT-FACE decal on the LEFT plate's OUTER face, centre OLD_DECAL_ALONG_IN from axle 2,
//    centred across the 2 in bar (ASSUMED -- measure where they really are and fix the 3 numbers below).
//    From the corner the outer face is seen ~75 deg edge-on: the CAD study gives ~18 x 4 px boxes, so the sensor
//    may or may not report them. They are used whenever they are seen.
//  * BRACE PANEL (0, new): 5.0 x 5.0 in black panel on the TOP of the brace, pushed against the LEFT plate and flush
//    with both brace ends (leaves 0.75 in on the right for the FlapJack belt). Four blocks 2.075 x 1.275 in.
//    Seen by BOTH corners; flat and facing up, so it is big in the picture (~20 x 32 px).
//  * STRIP (1, new): 6.78 x 0.75 in black strip on the INNER face of the plate FARTHER from the camera, bottom edge
//    on the brace top, starting at the brace's axle-2 end. Four blocks 1.2 x 0.6 in spread 4.8 in along the arm.
//    For the RIGHT camera = LEFT plate. NO mirrored strip for the LEFT camera: the FlapJack belt runs 0.1-0.6 in in
//    front of the RIGHT plate's inner face, right through the strip's band (CAD: lines at t 0.5-0.8 all hidden), so a
//    LEFT-corner camera uses the brace panel + the old LEFT-FACE decal (8 blocks; tested, see README).
// Print the new parts: tools/make_marker_sheet.py -> LINKS_arm_markers_letter.pdf.
// Positions in ARM terms: s = along the arm from axle 2, t = across it in the arm's plane (+ = up when the arm is
// level), y = robot left. ls / lw = printed block size along s / across (y for the panel, t for side faces).
struct ArmMarker { double s, t, y; int color; int panel; double ls, lw; };
constexpr int     COL_CYAN = 1, COL_MAGENTA = 2, COL_ORANGE = 3, COL_VIOLET = 4;   // AI Vision colour ids
constexpr int     PANEL_BRACE = 0, PANEL_STRIP = 1, PANEL_OLD_DECAL = 2;          // 1 and 2 lie on a side face
constexpr double  BR_S = 6.725, BR_DS = 1.1125, BR_DY = 0.7125, BR_LS = 2.075, BR_LW = 1.275;   // brace blocks
constexpr double  ST_T = 0.63, ST_LS = 1.2, ST_LW = 0.6;                                        // strip blocks
constexpr double  OLD_DECAL_ALONG_IN = 9.0;   // old decal centre from axle 2 (ASSUMED: the v4 instructions) (MEASURE)
constexpr double  OLD_DECAL_PERP_IN  = 0.0;   // above the axle line (0 = centred on the 2 in bar)            (MEASURE)
constexpr double  OLD_DECAL_FACE_Y_IN = ARM_PLATE_OUTER_Y_IN;   // outer faces (+ left / - right)          (CHECK)
constexpr double  OLD_P = 0.475, OLD_SQ = 0.85;   // square centre offset (0.95 pitch / 2), square size
constexpr int     MAX_MARKERS = 12;
// Camera on the RIGHT corner: brace panel + strip on the LEFT plate's inner face + old RIGHT-FACE decal.
constexpr ArmMarker MARKERS_RIGHT_CAM[MAX_MARKERS] = {
  {BR_S - BR_DS, BRACE_TOP_T_IN, +BR_DY, COL_CYAN,    PANEL_BRACE, BR_LS, BR_LW},   // 0 brace, axle-2 end, left
  {BR_S + BR_DS, BRACE_TOP_T_IN, +BR_DY, COL_MAGENTA, PANEL_BRACE, BR_LS, BR_LW},   // 1 brace, axle-3 end, left
  {BR_S - BR_DS, BRACE_TOP_T_IN, -BR_DY, COL_ORANGE,  PANEL_BRACE, BR_LS, BR_LW},   // 2 brace, axle-2 end, right
  {BR_S + BR_DS, BRACE_TOP_T_IN, -BR_DY, COL_VIOLET,  PANEL_BRACE, BR_LS, BR_LW},   // 3 brace, axle-3 end, right
  {5.6,  ST_T, +ARM_PLATE_INNER_Y_IN, COL_MAGENTA, PANEL_STRIP, ST_LS, ST_LW},       // 4 strip, from the axle-2 end
  {7.2,  ST_T, +ARM_PLATE_INNER_Y_IN, COL_ORANGE,  PANEL_STRIP, ST_LS, ST_LW},       // 5
  {8.8,  ST_T, +ARM_PLATE_INNER_Y_IN, COL_VIOLET,  PANEL_STRIP, ST_LS, ST_LW},       // 6
  {10.4, ST_T, +ARM_PLATE_INNER_Y_IN, COL_CYAN,    PANEL_STRIP, ST_LS, ST_LW},       // 7
  // old RIGHT-FACE decal (v4 DECAL_RIGHT): axle-2/top VIOLET, axle-3/top ORANGE, axle-2/bottom MAGENTA, axle-3/bottom CYAN
  {OLD_DECAL_ALONG_IN - OLD_P, OLD_DECAL_PERP_IN + OLD_P, -OLD_DECAL_FACE_Y_IN, COL_VIOLET,  PANEL_OLD_DECAL, OLD_SQ, OLD_SQ},
  {OLD_DECAL_ALONG_IN + OLD_P, OLD_DECAL_PERP_IN + OLD_P, -OLD_DECAL_FACE_Y_IN, COL_ORANGE,  PANEL_OLD_DECAL, OLD_SQ, OLD_SQ},
  {OLD_DECAL_ALONG_IN - OLD_P, OLD_DECAL_PERP_IN - OLD_P, -OLD_DECAL_FACE_Y_IN, COL_MAGENTA, PANEL_OLD_DECAL, OLD_SQ, OLD_SQ},
  {OLD_DECAL_ALONG_IN + OLD_P, OLD_DECAL_PERP_IN - OLD_P, -OLD_DECAL_FACE_Y_IN, COL_CYAN,    PANEL_OLD_DECAL, OLD_SQ, OLD_SQ}};
constexpr int N_MARKERS_RIGHT_CAM = 12;
// Camera on the LEFT corner: brace panel + old LEFT-FACE decal (v4 DECAL_LEFT: C, M, O, V).
constexpr ArmMarker MARKERS_LEFT_CAM[MAX_MARKERS] = {
  MARKERS_RIGHT_CAM[0], MARKERS_RIGHT_CAM[1], MARKERS_RIGHT_CAM[2], MARKERS_RIGHT_CAM[3],
  {OLD_DECAL_ALONG_IN - OLD_P, OLD_DECAL_PERP_IN + OLD_P, +OLD_DECAL_FACE_Y_IN, COL_CYAN,    PANEL_OLD_DECAL, OLD_SQ, OLD_SQ},
  {OLD_DECAL_ALONG_IN + OLD_P, OLD_DECAL_PERP_IN + OLD_P, +OLD_DECAL_FACE_Y_IN, COL_MAGENTA, PANEL_OLD_DECAL, OLD_SQ, OLD_SQ},
  {OLD_DECAL_ALONG_IN - OLD_P, OLD_DECAL_PERP_IN - OLD_P, +OLD_DECAL_FACE_Y_IN, COL_ORANGE,  PANEL_OLD_DECAL, OLD_SQ, OLD_SQ},
  {OLD_DECAL_ALONG_IN + OLD_P, OLD_DECAL_PERP_IN - OLD_P, +OLD_DECAL_FACE_Y_IN, COL_VIOLET,  PANEL_OLD_DECAL, OLD_SQ, OLD_SQ},
  MARKERS_RIGHT_CAM[0], MARKERS_RIGHT_CAM[0], MARKERS_RIGHT_CAM[0], MARKERS_RIGHT_CAM[0]};   // (unused fill)
constexpr int N_MARKERS_LEFT_CAM = 8;

constexpr bool    USE_DECAL_REF  = false;             // true after camera_test A (auto-cal + baseline) is pasted below
// AI VISION COLOUR SIGNATURES: ONE SET OF 4 PER DECAL (Dec 2026). The brace, the strip and the old decal are
// shaded very differently, so the same printed colour looks different at each -- each decal gets its own 4 taught
// colours (12 in all). The sensor holds only 7 signatures, so the program loads ONE set at a time into ids 1..4 and
// swaps sets between camera frames (brace -> strip -> old decal -> ...). Every colour box is tagged with the set that
// was loaded, and a block only ever matches a box from ITS OWN decal's set (color_ref.hpp sameSig).
// The sensor does NOT keep VEXcode's training: every program sends its colours (set_color). TO TEACH:
//   1. Arm at CHECK (0 deg), match-like light, VEXcode AI Vision Utility connected to the sensor.
//   2. Teach each decal's 4 blocks WHERE THEY SIT (brace colours on the brace, strip colours on the strip, ...).
//      Widen the saturation range first; keep the hue range <= ~20 (magenta and violet are only ~50 deg apart).
//   3. Nothing else (black panel, grey plates, field) may light up for that set.
//   4. Copy (red, green, blue, hue range, saturation range) into that decal's row below, by COLOUR.
//   5. Fine-tune live in camera_test (RIGHT = colour view, L2 = pick + hold a set, UP/DOWN hue, X saturation).
// A decal that can't be made reliable: set its VIS_SET_ENABLED to false (its blocks stay optional in the tables).
struct VisColor { uint8_t r, g, b; float hue_range, sat_range; };   // hue_range 1..40, sat_range 0.1..1
constexpr int VIS_N_SETS = 3;                                       // indexed by PANEL_BRACE / _STRIP / _OLD_DECAL
constexpr VisColor VISION_SETS[VIS_N_SETS][4] = {
  // Dec 5 2026 BEST GUESS from the 9 shop frames (IMG_4007-4015): image-agent fits in the sensor's own (uncorrected)
  // RGB space, except BRACE orange + magenta (hand-fit: the agent dropped near-white pixels, which the sensor does not).
  // The printed orange reads as PALE PINK (hue ~350, sat .14-.55, brightness ~.97): it is split from magenta by
  // SATURATION, not hue. Confirm/fine-tune in the AI Vision Utility under the event lights.
  { // PANEL_BRACE (top face of the arm brace, flat, well lit)
    {51,  228, 255, 13.0f, 0.200f},  // CYAN     agent fit: 99% centre coverage, 5% worst background
    {255, 77,  219, 18.0f, 0.150f},  // MAGENTA  hue 312 sat .70 +-.15 -> .55-.85 (keeps the pale orange out)
    {255, 171, 182, 22.0f, 0.200f},  // ORANGE   hue 352 sat .33 +-.20 -> .13-.53 (keeps white/grey surfaces out)
    {133, 57,  255, 8.0f,  0.125f}}, // VIOLET   agent fit: 80% centre coverage, 0.7% background
  { // PANEL_STRIP (inner face of the far arm plate, ~50 deg off-axis, in the arm's shadow)
    {51,  187, 255, 14.0f, 0.150f},  // CYAN     agent fit: 70% coverage (marginal), 8.7% background
    {255, 51,  201, 17.0f, 0.200f},  // MAGENTA  agent fit: 70% coverage, 0.6% background
    {255, 121, 166, 6.0f,  0.425f},  // ORANGE   agent fit, 35% background -> DISABLED in VIS_COLOR_ENABLED
    {125, 89,  255, 12.0f, 0.300f}}, // VIOLET   agent fit: 87% coverage, 8.7% background
  { // PANEL_OLD_DECAL (outer face of the near arm plate, ~75 deg edge-on) -- whole set DISABLED below
    {77,  195, 255, 14.0f, 0.300f},  // CYAN     agent fit, 47% background
    {255, 38,  201, 18.0f, 0.150f},  // MAGENTA  agent fit (the only good one on this panel)
    {255, 147, 188, 19.0f, 0.425f},  // ORANGE   agent fit, 86% background
    {191, 166, 255, 20.0f, 0.350f}}};// VIOLET   agent fit, 46% background, 45% coverage
// Dec 5 2026: brace + strip on, old decal off (3 of 4 colours unusable). 7 markers remain (MARK_MIN_SOLVE = 4).
constexpr bool VIS_SET_ENABLED[VIS_N_SETS] = {true, true, false};
// Per-colour switch inside an enabled set (CYAN, MAGENTA, ORANGE, VIOLET). Boxes of a disabled colour are thrown away
// before matching (color_ref.hpp SetCycle), so a bad colour cannot create wrong markers.
constexpr bool VIS_COLOR_ENABLED[VIS_N_SETS][4] = {
  {true, true, true,  true},     // BRACE: orange kept -- it is the washout warning for CAM TUNE
  {true, true, false, true},     // STRIP: orange off (35% background)
  {true, true, true,  true}};    // OLD_DECAL: set is off anyway
// CAM TUNE (hot_fix_v2: X + Y held 0.5 s, pre-match, arm goes level): counts which BRACE colours the camera sees.
// Orange washes out first, and when it did the field tags were washed out too -> it is the warning light.
// Not 4/4: run the sensor's auto white balance (start_awb) and look again, up to CAM_TUNE_AWB_TRIES times.
// There is NO way to read or set the sensor's exposure / brightness from PROS, and an AWB cannot be undone:
// each try just runs it again from wherever the sensor is.
constexpr int    CAM_TUNE_AWB_TRIES  = 3;
constexpr int    CAM_TUNE_SETTLE_MS  = 1500;  // after start_awb, before looking again (GUESS: not documented)
constexpr int    CAM_TUNE_MEASURE_MS = 1200;  // look this long per try
constexpr int    CAM_TUNE_ARM_MS     = 3000;  // max wait for the arm to reach level first
constexpr int    CAM_TUNE_HOLD_MS    = 500;   // X + Y held this long to start
// After a set swap, frames are ignored for this long so no picture taken with the OLD colours gets the new set's tag
// (the sensor runs at ~30 fps: 70 ms = 2 frames).
constexpr int    VIS_SWAP_SETTLE_MS = 70;
// Box clean-up before matching (color_ref.hpp mergeBlobs): same-colour, same-set boxes that overlap or are this close
// are ONE block split into fragments -> joined into their union box. Same-colour blocks are >= 32 px apart.
constexpr double BLOB_MERGE_GAP_PX = 3.0;
constexpr double BLOB_MIN_AREA_PX  = 10.0;  // smaller boxes (after joining) are speckle -> dropped
// Self-check at the match start: arm to ARM_CAMCHECK_DEG (arriving from ABOVE so gear backlash takes up the same
// way), average a few frames, solve the pitch / yaw / roll change vs the baseline recorded right after
// auto-calibration. LIMIT: an arm-angle (pot LEVEL) error still looks like a camera pitch error -- every marker is on
// the arm. Teach the pot LEVEL with a phone level.
constexpr double  ARM_CAMCHECK_DEG = 0.0; // = B+Dup PLATE CARRY and the auto start pose: all 12 markers in view (CAD study)
constexpr double  ARM_CAMCHECK_FROM_ABOVE_DEG = 6.0;  // go this far above CAMCHECK first, then come down onto it
constexpr double  CAMCHECK_SETTLE_DEG = 1.0;           // arm within this of CHECK ...
constexpr int     CAMCHECK_SETTLE_MS  = 250;           // ... for this long before frames are used
constexpr int     CAMCHECK_FRAMES     = 10;            // good FULL frames (3 sets, ~0.25 s each) to average (~2.5 s)
constexpr bool    DECAL_SOLVE_ROLL = true;             // solve pitch + yaw + roll (the strip makes roll well-defined)
constexpr int     CAMCHECK_TIMEOUT_MS = 5000;          // give up (keep the last correction) after this
constexpr bool    SELFCHECK_ON_START = true;           // Y+Dleft / Y+Dright: self-check first, then the Dining Room auto
constexpr int     MARK_MIN_SOLVE = 4;                  // markers needed for a solution
// Baselines, one per corner (camera_test A, arm at CAMCHECK, right after auto-calibration): marker centres in that
// corner's marker order (0,0 = not seen) + the arm angle. The self-check uses the one for CAM_SIDE.
constexpr double  REF_RIGHT_U[MAX_MARKERS] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
constexpr double  REF_RIGHT_V[MAX_MARKERS] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
constexpr double  REF_RIGHT_DEG = 0;
constexpr double  REF_LEFT_U[MAX_MARKERS]  = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
constexpr double  REF_LEFT_V[MAX_MARKERS]  = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
constexpr double  REF_LEFT_DEG  = 0;
constexpr double  REF_SEARCH_PX  = 14.0;   // after the whole pattern is lined up, each block must be this close
constexpr double  ALIGN_SEARCH_PX = 90.0;  // how far the whole pattern may have moved (the shift search)
constexpr double  REF_ARM_WINDOW_DEG = 6.0; // use the markers only with the arm this close to the baseline angle
constexpr double  REF_MAX_DEG    = 10.0;    // ignore a correction bigger than this (bad detection)
constexpr double  REF_MAX_RMS_PX = 2.5;     // ignore a frame whose blocks don't fit the solution this well
constexpr bool    COLORS_OFF_IN_APPROACH = true;   // colour detection only during the self-check / early run
// Auto-calibration (camera_test A): the arm visits these angles (from above), averages AUTOCAL_FRAMES per pose,
// then solves the lens position + pitch / yaw / roll so the CAD marker positions land on the seen blocks.
// CAD study: at -10 the brace's axle-2-end blocks are hidden, at +20 most of the strip is -- 4 poses keep >= 14
// sightings even for a LEFT-corner camera that sees only the brace panel.
constexpr int     AUTOCAL_N_POSES = 4;
constexpr double  AUTOCAL_POSES_DEG[AUTOCAL_N_POSES] = {-10.0, 0.0, 10.0, 20.0};
constexpr int     AUTOCAL_FRAMES     = 15;     // FULL frames (all colour sets) per pose
constexpr double  AUTOCAL_SIG_PX     = 1.0;    // block-centre noise after averaging (1-sigma)
constexpr double  AUTOCAL_PRIOR_POS_IN  = 1.0; // how much we trust the tape measure (1-sigma)
constexpr double  AUTOCAL_PRIOR_ANG_DEG = 15.0;// ... and the angle measurements (weak)
constexpr double  AUTOCAL_MAX_RMS_PX = 2.5;    // reject the result if the blocks don't fit this well
constexpr int     AUTOCAL_MIN_OBS    = 10;     // block sightings (over all poses) needed

// ---------------- PLATE HOLDER: the plate hangs from its PVC stem (Nov 28 2026) ----------------
// The game plate (10.5 in Mainstays plate + 1/2 in PVC stem + cap, Appendix E) hangs from the FlapJack fork: the fork
// slot goes around the stem under the cap, and the claw servo's hook holds the cap down. The fork slot is open at
// the front, so after the plate is set down the fork is lowered off the cap and the robot BACKS OUT of the stem.
//   * Measured: with the arm AND FlapJack level, the stem centre is 24.27 in ahead of the drive axle.
//   * Measured: the plate's bottom centre hangs 13.7 cm (5.39 in) below the point where the cap sits on the fork.
//   * CAD: the fork's top surface is 0.95 in below axle 3 (FlapJack kept level).
constexpr double PLATE_STEM_X_AT_LEVEL_IN = 24.27;                      // measured (arm 0, FJ 0)
constexpr double PLATE_HOOK_AHEAD_OF_AXLE3_IN = PLATE_STEM_X_AT_LEVEL_IN - (ARM_PIVOT_X_IN + FOREARM_LEN_IN);  // 4.04
constexpr double PLATE_HOOK_BELOW_AXLE3_IN = 0.95;                      // CAD fork top (MEASURE)
constexpr double PLATE_HOOK_Y_IN = 0.0;    // stem sideways from the robot centreline (CAD fork centre is +0.29: MEASURE)
constexpr double PLATE_HANG_IN = 13.7 / 2.54;                           // hook -> plate bottom centre, 5.39 in
constexpr double PLATE_RIM_H_IN = 0.75;    // plate bottom -> rim top (MEASURE the plate)
constexpr double TABLE_TOP_Z_IN = 3.625;   // = TABLE_TAG_Z_IN (tags lie on the table top)
// Where the plate centre is when it is set down (robot frame). From the geometry at ARM_AUTO_PLACE_DEG:
//   8.48 + 11.75 cos(-11.9) + 4.04 = 24.0 in.  (Was 19.0 for the old plate-on-fork arm.)  plate_test checks this.
constexpr double PLACE_X_IN = 24.0;
constexpr double PLACE_Y_IN = PLATE_HOOK_Y_IN;
// TOP of the plate rim while carried on the FINAL approach (ARM_AUTO_CARRY_DEG): bottom 4.375 + rim 0.75.
// The plate blocks the camera's view of the table -- the lower you carry it, the later the tag disappears.
constexpr double PLATE_CARRY_Z_IN = 5.125;
constexpr double TAG_OUTER_HALF_IN = 3.83;  // Circle21h7 data bits reach 4.5 modules (0.85 in) from the centre

// ---------------- Drive + motion model ----------------
constexpr double TRACK_WIDTH_IN   = 10.0;   // wheel center to wheel center (CAD: wheel at x=-5.0; assumes right wheel mirrors it)
constexpr double KV_INPS_PER_MV   = 0.0030; // steady wheel speed per mV (FIT THIS)
constexpr double TAU_S            = 0.25;   // first-order lag of MC55+motor+sled (FIT THIS)
constexpr double DEADBAND_MV      = 1200;   // below this the sled does not move (FIT THIS)
// ir_test Dec 5 2026 (left wheel, robot ON BLOCKS, so no floor load): 2000/4000/6000/8000 mV -> 4.1/10.0/16.3/21.6 in/s.
// Slope 0.0030 in/s per mV from 2000 to 6000 mV (= KV above, confirmed); above 6000 it flattens (0.0026); unloaded
// deadband ~650 mV (1200 kept: the floor adds load). Reverse at -4000 mV was ~9% slower than forward.
// The auto never drives a wheel past this: the speed model is linear and the IR count is exact up to here.
constexpr double AUTO_WHEEL_MAX_MV = 6000.0;

// Process noise: how much we distrust the motion model (1-sigma).
constexpr double SIG_V_FRAC  = 0.30;  // fraction of |v|
constexpr double SIG_V_MIN   = 0.8;   // in/s
constexpr double SIG_W_FRAC  = 0.30;  // fraction of |w|
constexpr double SIG_W_MIN   = 0.10;  // rad/s  (left/right motors never match exactly)

// ---------------- Measurement noise model ----------------
constexpr double SIG_PX        = 0.8;   // corner pixel noise (1-sigma), from Exercise E2
constexpr double SIG_PITCH_DEG = 0.6;   // robot rocking on the sled (1-sigma)
constexpr double SIG_FLOOR_IN  = 0.15;  // never claim better than this
constexpr double GATE_CHI2     = 9.21;  // 99% gate for 2 degrees of freedom
constexpr double SIDE_TOL_FRAC = 0.30;  // reject tags whose projected sides are off by >30%
constexpr int    VISION_LATENCY_MS = 50;// measure this in Exercise E3
constexpr int    REINIT_AFTER_REJECTS = 4; // this many gate rejections in a row -> restart the track

// ---------------- Approach controller ----------------
constexpr double KP_TURN        = 2.2;   // rad/s per rad of bearing error
constexpr double KP_DRIVE       = 0.9;   // in/s per inch of along-track error
constexpr double V_MAX_INPS     = 14.0;  // approach speed cap
constexpr double V_MIN_INPS     = 4.0;   // slower than this and the sled stalls
constexpr double W_MAX_RADPS    = 1.6;
constexpr double TURN_IN_PLACE_DEG = 25.0; // bigger bearing error -> pivot first
constexpr double COMMIT_EX_IN   = 6.0;   // go blind no later than this (plate-to-target)
constexpr double COMMIT_MAX_EY_IN = 1.2; // ...and lateral error is below this
// Dec 5 2026 (Hot_Fix_v4) COMPETITION AUTO: sweeps back and forth, drives in deeper and sweeps again, and RETRIES
// (backs out, searches again) instead of giving up when it loses the table. Old values in brackets.
constexpr double LOST_TIMEOUT_S = 1.2;   // [0.6] coast this long without a measurement, then RETRY
constexpr double MAX_SIGMA_IN   = 5.0;   // [3.0] RETRY if the estimate gets this uncertain
constexpr double ENTER_DIST_IN  = 20.0;  // Hot_Fix_v4: 20 + sweep rounds (SEARCH_*) reach ~62 in deep while LOOKING. Sim, right
                                         //   encoder dead: 20 in 170/200 placed (24 in farther back 171/200); 60 straight in 17/200
                                         //   (drives past a near table) / 78/200. Old note:  // open-loop roll-in past the doorway tape. Was 18: on the field (Dec 5 2026) the
                                         //   robot stopped well short and never saw a table tag; driver asked for >3x.
                                         //   ENTER still ends EARLY the moment a table tag is seen (-> APPROACH).
constexpr double ENTER_V_INPS   = 14.0;  // [10] (AUTO_WHEEL_MAX_MV 6000 caps the wheels at ~14.4 in/s anyway)
constexpr double SEARCH_W_RADPS = 0.7;   // [0.5] pivot rate while hunting for a table tag
constexpr double SEARCH_SWEEP_DEG = 70.0;   // sweep this far each way (Y+D side first, then the other way)
constexpr double SEARCH_ADVANCE_IN = 14.0;  // no tag after a full sweep: drive in this much more, sweep again
constexpr int    SEARCH_ROUNDS    = 4;      // sweeps in all
constexpr double SEARCH_TIMEOUT_S = 30.0;   // [3.0] total search time
constexpr double RETRY_BACK_IN    = 10.0;   // lost the table: back out this far, then sweep again
constexpr int    AUTO_MAX_RETRIES = 3;
constexpr double COMMIT_V_INPS    = 8.0;    // [6 = V_MIN+2] last blind push onto the table
constexpr double AUTO_TIMEOUT_S = 45.0;  // [15]
constexpr int    AUTO_POSITION_MS = 2000;   // Y + D-pad: robot still until arm at AUTO CARRY + FJ level (max)
constexpr double AUTO_POSITION_ARM_TOL_DEG = 3.0;
constexpr double AUTO_POSITION_FJ_TOL_DEG  = 4.0;
constexpr double BACKOUT_DIST_IN = 8.0;

// ---------------- OPTIONAL: IR wheel encoders (BEST IR Sensor Kit) ----------------
// Plan B / Plan A+: a painted stripe disc on a TEAM-MADE part of each drive
// axle, read by a BEST IR sensor on a 3-wire port. Single channel: direction
// comes from the commanded voltage sign. Set USE_IR_ENCODER = false to run
// on the motion model alone (the default -- works without any IR hardware).
constexpr bool   USE_IR_ENCODER     = true;    // left wheel: receiver on G, emitter on H (decal from make_wheel_decal.py)
constexpr bool   USE_RIGHT_ENCODER  = true;    // right wheel: receiver on E, emitter on F
constexpr char   ADI_ENC_RIGHT_RX   = ADI_IR_RX_RIGHT;
// Receiver output type -- find out with ir_test (A switches DIGITAL / ANALOG live): if DIGITAL never changes as the
// stripes pass but ANALOG shows a span of several hundred counts, set IR_ANALOG = true. (tracker/ir_counter.hpp)
constexpr bool   IR_ANALOG           = false;
constexpr int    IR_MIN_SPAN         = 150;   // analog: dark-to-light span needed before edges are counted
constexpr double WHEEL_DIAM_IN      = 10.0;
constexpr int    ENC_STRIPES        = 24;    // black stripes around the circle (24 black + 24 white bands)
// SPEED LIMIT on the counting (Dec 2026): with the IR spot over a black/white boundary the reading flickers and used
// to count turns faster than the motor can spin. Every counted edge must be physically possible:
//   * a new reading must stay put for IR_MIN_STABLE_MS (half an edge-time at full speed) before it can count;
//   * edges are counted at most every IR_MIN_EDGE_MS (= the motor's free speed); a sooner one waits, it is not lost;
//   * an edge counts only if the steady reading differs from the last COUNTED one, so a flicker burst that ends on
//     the side it started from adds nothing.
constexpr double IR_MAX_WHEEL_RPM   = 43.0;   // drive motor free speed (wheel rpm)
constexpr int    IR_EDGES_PER_REV   = 48;     // 24 black + 24 white bands = 48 counted edges per wheel revolution
// The Brain refreshes a 3-wire input only every 10 ms, so every band LOOKS 10, 20, 30 ... ms long. At full speed
// (ir_test Dec 5 2026, 8000 mV on blocks: 33 edges/s = 41 rpm) a third of the bands looked 20 ms long, and the old
// 29.07 ms spacing threw them away: 73 of 99 edges counted. Allowing one refresh of jitter (19.07 ms) counts 90-91 of 99
// at 8000 mV and every edge up to 6000 mV (replay of irtest3.txt). The rest are 10 ms bands the flicker filter must
// keep rejecting -- so the auto keeps its wheels at or below AUTO_WHEEL_MAX_MV, where the count is exact.
constexpr double IR_ADI_PERIOD_MS   = 10.0;   // 3-wire input refresh
constexpr double IR_MIN_EDGE_MS     = 60000.0 / (IR_MAX_WHEEL_RPM * IR_EDGES_PER_REV) - IR_ADI_PERIOD_MS;   // 19.07 ms
constexpr double IR_MIN_STABLE_MS   = 0.5 * 60000.0 / (IR_MAX_WHEEL_RPM * IR_EDGES_PER_REV);              // 14.5 ms
// RIGHT encoder health (tracker/encoder_health.hpp): used only after its count moved this much ...
constexpr long   ENC_ALIVE_EDGES    = 12;     // a quarter wheel turn
// ... and dropped for the rest of the program if it stays still while driven for one LEFT wheel turn.
constexpr long   ENC_DEAD_EDGES     = 48;
// Where on the wheel face the IR sensor looks. Does NOT change the distance math
// (that only needs WHEEL_DIAM_IN and ENC_STRIPES) -- it only sets how wide each
// painted band is, which must be comfortably wider than the IR sensor's spot.
constexpr double ENC_READ_RADIUS_IN = 4.5;
constexpr double IR_SPOT_IN         = 0.15;  // approx. width the IR sensor "sees" at its mounting gap (measure!)
constexpr double ENC_DISC_PER_WHEEL = 1.0;   // disc revs per wheel rev (1.0 = disc on wheel axle)
constexpr double SIG_ENC_FRAC       = 0.08;  // wheel slip/scrub on the sled (1-sigma, fraction of |v|)
constexpr double SIG_ENC_V_MIN      = 0.4;   // in/s
constexpr double SIG_ENC_W_MIN      = 0.08;
constexpr double ENC_W_BLEND_S      = 0.05;  // both-wheel mode: smoothing of the measured turn rate. Was 0.30: that lag
                                             //   ALWAYS left the heading behind in the right-hand pivot -> the -1.8..-2 in
                                             //   lateral bias (the old "open item"). Sim Nov 28: 145 -> 285 / 300.
constexpr double ENC_W_TRUST        = 0.5;   // 0 = turn rate from model only, 1 = from ticks only  // rad/s
// inches of wheel travel per counted edge (both edges of every stripe counted)
constexpr double ENC_IN_PER_EDGE = 3.14159265358979 * WHEEL_DIAM_IN / (2.0 * ENC_STRIPES * ENC_DISC_PER_WHEEL);
// Width of one painted band at the read radius (on the disc, not the floor).
constexpr double ENC_BAND_IN = 3.14159265358979 * ENC_READ_RADIUS_IN / ENC_STRIPES;
static_assert(IR_EDGES_PER_REV == (int)(2 * ENC_STRIPES * ENC_DISC_PER_WHEEL), "IR_EDGES_PER_REV must match the decal");
static_assert(ENC_BAND_IN >= 3.0 * IR_SPOT_IN,
              "Encoder bands too narrow for the IR spot: use fewer stripes or read farther out");

// ---------------- OPTIONAL: contact switches (Consumable Kit: 3x Omron SS-01GL13PT) ----------------
// Wire each switch COM -> ground (black) and NO -> signal (white) through a
// Screw Terminal Sensor Interface Cable. The 3-wire port pulls the signal high,
// so a PRESSED switch reads 0.
constexpr int    SWITCH_PRESSED_LEVEL = 0;
// 1) Plate switch on the FlapJack: pressed = plate clamped. Blocks starting auto
//    without a plate, and ends PLACE when the plate is released.
constexpr bool   USE_PLATE_SWITCH = false;
constexpr char   ADI_PLATE_SWITCH = 'C';
// 2) Table-edge whisker: a piano-wire feeler hanging from the arm that brushes the
//    table top's front edge. Gives the blind finish an exact "edge is HERE" fix.
constexpr bool   USE_EDGE_WHISKER = false;
constexpr char   ADI_EDGE_WHISKER = 'C';   // needs a free port: share C with the plate switch OR use the expander
constexpr double WHISKER_X_IN     = 16.0;  // whisker contact point ahead of the drive axle (MEASURE)
constexpr double WHISKER_LAG_IN   = 0.2;   // travel past first touch before the switch clicks (Exercise W1)
constexpr double SIG_WHISKER_IN   = 0.3;   // 1-sigma of that fix
constexpr double WHISKER_WINDOW_IN = 6.0;  // accept a touch if the edge is within this of where we expected it.
                                           // NOT a sigma gate: a real touch beats a drifted estimate.
constexpr double WHISKER_MAX_CREEP_IN = 5.0; // if we 'arrive' but never felt the edge, creep this much more
constexpr double TABLE_HALF_IN    = 6.0;   // half the 12 in table top
// 3) Front bumper on the base: unexpected contact during the run -> ABORT.
constexpr bool   USE_FRONT_BUMPER = false;
constexpr char   ADI_FRONT_BUMPER = 'C';   // needs the 3-wire expander (no free port)

// ---------------- Loop timing ----------------
constexpr int LOOP_MS   = 10;
constexpr int VISION_EVERY_N_LOOPS = 2;  // poll the camera every 20 ms

} // namespace cfg