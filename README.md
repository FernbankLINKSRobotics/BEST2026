# hot_fix_v2 -- FULL match program, Brain SLOT 8 (Dec 5 2026). Replaces hot_fix_v1 in slot 8.
Same as hot_fix_v1 (axis fix, arm/FlapJack voltage-while-held, v3 map, L1+L2+R1+R2 POTS OFF) plus:
- CAM TUNE: X + Y held 0.5 s (pre-match, robot on the field in match light). Arm goes level, BRACE colours only, robot
  still, ~1.2 s look. All 4 brace colours seen -> CAM OK. Missing (orange goes first = washed out; the tags washed out
  with it) -> auto white balance (start_awb) and look again, up to 3x (~3 s each). Controller line 3: CAM OK /
  CAM OK after AWB / CAM n/4 no orng. Brain line 4 'tune:' shows the last result. Terminal: CAMTUNE lines.
  PROS has no exposure/brightness control and an AWB can't be undone -- what the last try leaves is what you play with.
- Colours (config.hpp VISION_SETS): best guess from the 9 shop frames. Old decal panel OFF, strip orange OFF
  (new per-colour switch VIS_COLOR_ENABLED). The marker self-check is still not used in matches (no auto-cal pasted,
  USE_DECAL_REF false): the auto uses field tags + the taped camera position, as before.
Brain line 0 / controller line 3 at start-up: "hot_fix_v2".

# hot_fix_v1 -- FULL match program, Brain SLOT 8 (renamed Dec 4 2026 from "Flappy", slot 1)
Folder, project.pros project_name and BUILD_TAG are all hot_fix_v1; `pros mu` uploads to slot 8. Brain line 0 and
controller line 3 show "hot_fix_v1" at start-up -- if they don't, the Brain is running another program.

# links_vision -- FULL match program (slot 1, "Flappy")

## Dec 4 2026 update (c): BUTTON MAP = layout v3 + POTS OFF switch
Button map checked line by line against LINKS_701_Driver_Cheat_Sheet_v3 (no newer map exists): left-stick full-speed
arcade (axis 3 fwd/back, axis 4 turn), right stick half speed (left wins), L1/L2 arm, R1/R2 FlapJack, D-pad claw,
B/Y/A combos, A+X+B+Up+Down stow, new shoulder press cancels a preset, any press after 1 s cancels the auto.
ADDED (not on the v3 sheet -- add it): L1+L2+R1+R2 together = POTS OFF, all pot data bypassed:
  arm + FlapJack plain voltage while held (nothing powered when released); B+L/R setpoint steps refused (POTS OFF);
  A/B macros do only their claw part ('POTS OFF: claw only'); camera self-check skipped; auto place = timed pulses
  (NOPOT_PLACE_* in main.cpp, same as Sensorless: tune them) + timed lift after the back-out. Set the carry pose by hand.
  Press all four again = pots ON, joints hold where they are. Controller line 2 'FJ: pots off', line 3 'POTS OFF (L+R x4)'.

## Dec 4 2026 update (b): ARM / FLAPJACK CONTROL FIXED
src/main.cpp runArm(): L1/L2 (R1/R2) HELD = plain voltage (ARM_MV / FLAPJACK_MV, same feel as Sensorless); on release
the closed loop HOLDS where the joint stopped. Soft limits / FlapJack stops / pinned pot ends still enforced.
Was: the held button moved the target at 60 deg/s; kp x small error could not beat deadband + gravity, the arm fell
>15 deg behind, the runaway check latched RUN!, and nothing ever cleared it -> arm dead for the rest of the run
(laptop sim: tripped after 5-20 deg at every arm speed tried). Now every new press / macro / setpoint step / auto
start clears a RUN! fault. If RUN! comes back right after a macro or on release: the motor runs backwards for the pot
-> PORT_ARM = -4 (or PORT_FLAPJACK = -5) in config.hpp. Check: L1 must RAISE the arm, R1 must raise the fork tip.

## Dec 4 2026 update
Unchanged from PROS 8d5fde8 except manual_version/main.cpp: removed the Nov 13 stick X/Y swap (it stacked on the
Dec 3 port fix and made stick UP turn the robot). src/main.cpp already read the sticks normally.
Laptop tests (test/): pot_check FAILS 1 -- 'arm level, fork down' (-90) is outside the FlapJack soft limit (-87.9:
pot end at raw 13 minus the 4 deg margin). ir_counter_test FAILS 2 -- near free speed (42 rpm) with edge flicker
it counts ~46.5 of 48 per rev (no slack between 42 and the 43 rpm limit). color_ref_test no longer builds (old API).

All five programs ship the SAME include/tracker/ (from the PROS branch, Dec 4 2026 16:50, commit 8d5fde8):
Dec 2026 pot tables (set 3, arm pot rubber-banded: arm level 2580.5, up 1126.5, bottom 4014; FlapJack level 1339.5,
down 40, up 2794.5; band flip 2326 ~ +15.7 deg; FlapJack stops at 5 arm positions), the 43-RPM IR counter, the
per-decal AI Vision colour sets, drive ports LEFT = 2 / RIGHT = -1. Keep include/tracker/ identical in every program:
after pasting new numbers into one config.hpp, copy that file into the others.
Each folder is a complete PROS 4.2.3 project with its own name + Brain slot: open it, `pros make clean`, `pros mu`.
Syntax-checked against the PROS headers with g++ (Dec 4); not built with the ARM toolchain -- run `pros make` first.

---
(older notes below)

# links_vision v5j (Nov 28 2026) -- LINKS BEST Team 701 match program (PROS 4): controls v2 + Dining Room auto + arm-marker camera auto-calibration

1. `pros c new links_vision` (PROS 4 kernel), copy `include/tracker/` into the project's `include/`, replace `src/main.cpp`.
   src/main.cpp = the FULL program (v5e): arm + FlapJack pots, both IR encoders, AI Vision camera, driver macros,
   arm-marker self-check, Dining Room auto. manual_version/main.cpp = the stripped fallback (no pots / encoders).
2. Edit `include/tracker/config.hpp` (ports, camera tape measure, presets marked TEACH, claw positions).
3. `pros mu`. Day-1 order: MC55 drive test -> ir_test -> pot_test (LEVEL, signs, presets) -> print + glue markers -> camera_test (A).

DRIVER CONTROLS = Best_2026_Controller_Controls_v2.xlsx (controls group). Left stick full-speed arcade (priority),
right stick ~1/2 speed; L1/L2 arm, R1/R2 FlapJack; D-pad alone = claw (LEFT open, RIGHT closed, UP finger up,
DOWN finger down); B+L/R setpoint stepping, B+Dup PLATE CARRY, B+Ddown PLATE CHECK; A+Dup DOOR OPEN, A+Dleft
TOP 3 BREAD, A+Dright MEAT LEVEL 2, A+Ddown LEVEL 1; Y+Dleft / Y+Dright start the auto (left / right search);
A+X+B+Dup+Ddown held 0.5 s = STOW; X held blocks A/B macros. During auto any NEW press after 1 s cancels it.
Controller screen: line 1 mode/macro, line 2 FlapJack angle, line 3 warnings (NO PLATE, CAM CHECK SKIPPED, CAM SIDE WRONG).
Changed from the old code: B no longer abandons (any new press does); X calibration dump moved to camera_test only.

CAMERA (Nov 28 2026): RIGHT front corner (CAM_SIDE -1). Tape measure from the front-middle of the base plate:
lens 49.4 cm up (19.45 in), 108 mm behind the base front edge (X 4.75 in ahead of the drive axle), 19 cm off centre
(Y -7.48 in), pitch 48.9 down, roll 90 (portrait). YAW: AIM 30 deg INWARD (config +/-30). 20 shows all markers too
but has only ~5 deg of margin before blocks drop out (15 loses them); sim 285/300 at 20 vs 295/300 at 30, and with a
camera knocked 3 deg outward + self-check 262 vs 292. Auto-calibration measures the real yaw either way.

ARM (Arm.stl): axle 2 (pivot) X 8.48 Z 12.39 in, forearm 11.75 in, two 1/2 in plates (inner faces +/-2.875, outer
+/-3.375), 1/2 in brace between them (s 4.22-9.23 in from axle 2, top face 0.25 in above the axle line).

PLATE HOLDER (plate_geom.hpp, test/plate_test.cpp): the plate HANGS from its PVC stem; the fork slot goes around the
stem under the cap. Measured: stem centre 24.27 in ahead of the drive axle with arm + FlapJack level; plate bottom
13.7 cm below the hook. CAD: fork top 0.95 in below axle 3. -> arm stays near level: AUTO CARRY -8.2 deg (plate
0.75 in above a table top), AUTO PLACE -11.9 (plate on the table), AUTO RELEASE -13.9 (fork 0.4 in below the cap),
PLACE_X_IN 24.0, PLATE_CARRY_Z_IN 5.125 (rim top). PLACE SEQUENCE CHANGED (both programs): lower onto the table ->
open the hook -> lower the fork off the cap -> BACK OUT (slot is open at the front) -> only then lift. The old
"lift, then back out" would have picked the plate up again. MEASURE: PLATE_HOOK_Y_IN (stem sideways, CAD fork centre
is +0.29 in), PLATE_RIM_H_IN, fork drop.

BENCH TESTS (v5j): pot_test v5 and ir_test v5 now build from THIS include/tracker/ (same config.hpp, same code paths).
IR: the edge counting moved to tracker/ir_counter.hpp (digital or analog receiver, config.hpp IR_ANALOG, 2-sample
debounce); the match program and ir_test both use it. Laptop: test/ir_counter_test.cpp.
IR SPEED LIMIT (Dec 2026): with the spot on a black/white boundary the reading flickered and counted turns faster
than the motor can spin. Now (config.hpp IR_MAX_WHEEL_RPM = 43, 48 edges/rev) a reading must hold for 14.5 ms (half
an edge-time at free speed) before it counts, edges are counted no faster than one per 29.07 ms (a sooner one waits,
it is not lost), and a flicker burst that ends where it started counts nothing. EdgeCounter.flicker tallies the
ignored changes. The ir_test bench program (IR-Test branch) has its own config copy: bring these over to test there.

AI VISION COLOURS (v5h): the sensor does not keep VEXcode's training -- each program sends its own colours at start-up.
Ours were the print's hex values (never seen exactly under real light), and the match program only sent them when
USE_DECAL_REF was true. Now: config.hpp VISION_COLORS holds r, g, b, hue range, saturation range PER colour (copy them
from the old VEXcode project's generated "aivision::colordesc" lines, or teach in the AI Vision Utility); the match
program always loads them and prints VISCOLOR lines (read back from the sensor); camera_test prints what the sensor held
BEFORE it started (run the old VEXcode program first, no power cycle -> may show VEXcode's trained values) and what it
loaded, and in colour view (RIGHT) UP/DOWN change the hue range and X the saturation range live, printing rows to paste.

AI VISION COLOUR SETS (Dec 2026): the brace, strip and old decal are shaded so differently that one signature per
colour could not cover all three, and narrow matches split blocks into fragments (off-centre boxes). Now:
  * config.hpp VISION_SETS = 3 decal sets x 4 colours = 12 signatures, each TAUGHT WHERE ITS DECAL SITS (see the
    comment above VISION_SETS). VIS_SET_ENABLED switches a decal off.
  * The sensor holds 7 signatures, so one set at a time is loaded into ids 1..4 and the sets are swapped between
    frames (color_ref.hpp SetCycle, VIS_SWAP_SETTLE_MS). Every box is tagged with its set; a block only matches a box
    from ITS OWN decal's set (sameSig). The self-check and auto-cal use FULL frames (every set seen once, ~0.25 s).
  * mergeBlobs joins fragments of one block (same colour + set, within BLOB_MERGE_GAP_PX) and drops speckle.
  * camera_test colour view: B = which set (ALL / one held), UP/DOWN/X tune it, LEFT = MK/XBOX log of predicted vs
    seen boxes. Laptop: test/blob_cycle_test.cpp.

POTENTIOMETERS (pot_test, Dec 2026, set 3; arm pot now rubber-banded) -- raw -> degrees through measured tables:
  ARM: up 1126.5 = +90, level 2580.5 = 0, full bottom 4014 = -75.5 (CAD). Full back 20 = +158.5 (limit 22, stow 30),
  bottom limit 4010, start 494 = +129.2. The rubber band takes up the gear play but goes slack and REVERSES at raw 2326
  (~15.7 deg): the reading floats near there, so don't park the arm on it (TOP 3 BREAD at 15 deg is next to it).
  FLAPJACK (reads the ground angle): with the arm level down 40 = -90, level 1339.5 = 0, up 2794.5 = +90. The same fork
  angle reads higher as the arm rises (level: 1257.5 bottom / 1339.5 level / 1470.5 up / 1760 back; plumb: 2794.5 /
  2933.5 up) -> an arm-dependent shift (FJ_SHIFT_*) is removed first; all 7 known points come out within 0.3 deg.
  FlapJack stops at five arm positions (back / start / up / level / bottom, FJ_LIM_*), 4 deg margin, pot kept inside
  13..4080 (arm up, fork folded back pins the pot = soft stop at the guard). Measured: start brace, bottom floor;
  converted from Nov 28 (re-measure): up LO, level HI, bottom HI; full-back LO set just below the measured fork level.
  L1+L2+R1+R2 together switch both pots OFF (plain voltage, "POTS OFF" on the controller) and back ON.
  *_RAW_SHIFT re-zeroes a slipped pot from one new LEVEL reading. Check: test/pot_check.cpp.
  PROGRAM START: GO_TO_START_ON_RUN = false (default) -> nothing powered until L1/L2/R1/R2, a macro or the auto.

ARM MARKERS (all in the 4 hub-confirmed colours -- no new colours needed). RIGHT camera: 12 blocks, LEFT camera: 8.
  * OLD forearm decals (kept, already glued): ASSUMED on the plates' OUTER faces, centre 9.0 in from axle 2, centred
    on the bar -- measure and fix OLD_DECAL_ALONG_IN / OLD_DECAL_PERP_IN / OLD_DECAL_FACE_Y_IN. From the corner the
    outer face is ~75 deg edge-on: ~18 x 4 px boxes, so the sensor may not report them; they are used when it does.
    The RIGHT camera sees the RIGHT-FACE decal, the LEFT camera the LEFT-FACE decal.
  * NEW brace panel 5.0 x 5.0 in on the brace TOP (print tools/make_marker_sheet.py -> LINKS_arm_markers_letter.pdf),
    against the LEFT plate, flush with both brace ends. ~20 x 32 px blocks, seen from BOTH corners.
  * NEW strip 6.78 x 0.75 in on the LEFT plate's INNER face, bottom edge on the brace, from its axle-2 end -- for the
    RIGHT camera only. Colour order (axle-2 end first) MAGENTA ORANGE VIOLET CYAN.
  * NO mirrored strip for the LEFT camera: on the RIGHT plate's inner face the FlapJack belt runs 0.1-0.6 in in front
    of exactly the strip's band. CAD ray-cast (25 points per block): 0/4 mirrored blocks visible at any arm angle
    (tools/camera_view_LEFT_with_mirrored_strip_HIDDEN.png). Above the belt (t > 0.9) and below it (t < 0.45) only
    0.1-0.2 in of face is left -- too thin.
  CAD study (tools/cad_view_study.py Arm.stl [--left]): arm 0 / +10 -> RIGHT 12/12, LEFT 8/8 visible.

CAMERA ON EITHER CORNER (switch by quadrant): calibrate ONCE on each corner (camera_test A prints CAL_RIGHT_* /
REF_RIGHT_* or CAL_LEFT_* / REF_LEFT_* for the corner it is on); keep both blocks in config.hpp. Switching corners is
then: move the camera to the other riser, set CAM_SIDE, rebuild. The self-check catches a CAM_SIDE that was not changed.
marker_test runs BOTH corners. LEFT corner (brace + old decal): auto-cal and self-check pass like the RIGHT one. If the
old decal is NOT reported, the LEFT camera has only the 4 brace blocks: still passes (table point < 0.2 in) but roll is
noisier (~2.5 deg in the self-check) -- the 4th auto-cal pose (+20) was added so it still gets 14 sightings.
Sim note: host_sim only models a table to the robot's RIGHT (pivot right). There the RIGHT camera scores 285/300 and a
LEFT camera 123/300 -- so put the camera on the side the robot turns toward (the table side), which is presumably what
your quadrant rule does.

AUTO-CALIBRATION (camera_test, press A): arm visits -10 / 0 / +10 / +20 deg (from above), 30 frames each; autocal.hpp
solves lens X/Y/Z + pitch/yaw/roll (tape measure = start + soft prior 1 in / 15 deg), records the self-check
baseline at 0 deg and prints that corner's CAL_<side>_* + REF_<side>_* lines -> paste, USE_DECAL_REF = true.
MATCH-START SELF-CHECK (full program, Y+D): up to 12 blocks; "CAM SIDE WRONG" if the mirrored corner explains the
picture better. LIMIT: a pot LEVEL error looks like a camera error (1 deg -> ~0.6-0.8 in at the table).

ENCODER FIX: ENC_W_BLEND_S 0.30 -> 0.05. The slow filter on the encoder turn rate left the heading behind after the
right-hand pivot -> the lateral bias (-0.65 in before, -2 in with the plate at 24 in). Sim lateral bias now -0.09 in.

Laptop (no robot):
    cd test && g++ -std=c++17 -O2 -I../include marker_test.cpp -o marker_test && ./marker_test [px noise] [1=old unseen]   # both corners
    g++ -std=c++17 -O2 -I../include plate_test.cpp -o plate_test && ./plate_test
    g++ -std=c++17 -O2 -I../include pot_check.cpp -o pot_check && ./pot_check
    g++ -std=c++17 -O2 -I../include ir_counter_test.cpp -o ir_counter_test && ./ir_counter_test
    g++ -std=c++17 -O2 -I../include host_sim.cpp -o host_sim
    ./host_sim mc 300 0 0.15 0 48.9 1                # nominal, both IR encoders
    ./host_sim mc 300 2 0.15 0 48.9 1 0 0 0 -3       # camera bumped +2 pitch / -3 yaw, NO self-check
    ./host_sim mc 300 2 0.15 0 48.9 1 0 1 0 -3       # same, self-check ON
    python tools/cad_view_study.py Arm.stl [--left] [--render 0 20]   # needs trimesh rtree embreex matplotlib
    python tools/make_marker_sheet.py ; python tools/calib_fit.py --selftest
Results (Nov 28): marker_test ALL PASSED for BOTH corners (also with 1.5 px noise and with the old decals unseen); auto-cal recovers
1-1.5 in / 6-10 deg tape errors to < 0.2 deg / 0.05 in. Sim, plate at 24.0 in: both encoders 285/300 (yaw 30: 295),
left encoder only 241, no encoders 187; bumped camera 11/300 -> 262/300 with the self-check.

AI-drafted starter code: disclose and cite per the 2026 Engineering Notebook rules.

MANUAL + OPTIONAL CAMERA VERSION (Nov 13 2026, fallback only): manual_version/main.cpp uses the 4 MC55 motors, the claw servo and the AI Vision
sensor IF it is plugged in (checked every 0.5 s). No pots, IR encoders or switches. Nothing moves at startup.
Map: left stick full-speed arcade, right stick 1/2 speed, L1/L2 arm, R1/R2 FlapJack, D-pad claw (LEFT open, RIGHT
closed, UP finger up, DOWN finger down), Y+Dleft / Y+Dright start the Dining Room auto (needs the camera), A/B/X unused.
Before the auto, set the arm to the carry pose BY HAND (no pot). The place step is timed: tune PLACE_* in main.cpp.
Sim, camera only (no encoders): ./host_sim mc 300 0 0.15 0 45 0 -> 228/300 (vs 266/300 with both encoders).
Since v5e the full program (pots, encoders, macros, self-check) is src/main.cpp; to run the fallback, copy
manual_version/main.cpp over src/main.cpp.
