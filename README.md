# links_vision v5 (Nov 28 2026) -- LINKS BEST Team 701 match program (PROS 4): controls v2 + Dining Room auto + arm-marker camera auto-calibration

1. `pros c new links_vision` (PROS 4 kernel), copy `include/tracker/` into the project's `include/`, replace `src/main.cpp`.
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
(Y -7.48 in), pitch 48.9 down, roll 90 (portrait). YAW NOT MEASURED: config keeps 20 inward. The CAD study needs
>= ~20 deg inward for all markers at the check pose; aim 20-30 inward. Auto-calibration finds the real numbers.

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

MANUAL + OPTIONAL CAMERA VERSION (Nov 13 2026): src/main.cpp uses the 4 MC55 motors, the claw servo and the AI Vision
sensor IF it is plugged in (checked every 0.5 s). No pots, IR encoders or switches. Nothing moves at startup.
Map: left stick full-speed arcade, right stick 1/2 speed, L1/L2 arm, R1/R2 FlapJack, D-pad claw (LEFT open, RIGHT
closed, UP finger up, DOWN finger down), Y+Dleft / Y+Dright start the Dining Room auto (needs the camera), A/B/X unused.
Before the auto, set the arm to the carry pose BY HAND (no pot). The place step is timed: tune PLACE_* in main.cpp.
Sim, camera only (no encoders): ./host_sim mc 300 0 0.15 0 45 0 -> 228/300 (vs 266/300 with both encoders).
The full program (pots, encoders, macros, self-check) is saved in full_version_backup/main.cpp.
