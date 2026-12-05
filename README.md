# Dec 5 2026: shared config.hpp updated (best-guess AI Vision colours, old-decal panel off, strip orange off via the
# new per-colour switch VIS_COLOR_ENABLED, CAM TUNE settings). Keep include/tracker/ identical in all programs.

# camera_test (slot 2) -- Camera-test branch 2516c79 + Dec 2026 pot tables

## Dec 4 2026 update
main.cpp unchanged except the arm pot is read as an absolute value (same as the match program). The new tables
matter here: auto-cal poses and CAMCHECK use the arm angle from the pot.

All five programs ship the SAME include/tracker/ (from the PROS branch, Dec 4 2026 16:50, commit 8d5fde8):
Dec 2026 pot tables (set 3, arm pot rubber-banded: arm level 2580.5, up 1126.5, bottom 4014; FlapJack level 1339.5,
down 40, up 2794.5; band flip 2326 ~ +15.7 deg; FlapJack stops at 5 arm positions), the 43-RPM IR counter, the
per-decal AI Vision colour sets, drive ports LEFT = 2 / RIGHT = -1. Keep include/tracker/ identical in every program:
after pasting new numbers into one config.hpp, copy that file into the others.
Each folder is a complete PROS 4.2.3 project with its own name + Brain slot: open it, `pros make clean`, `pros mu`.
Syntax-checked against the PROS headers with g++ (Dec 4); not built with the ARM toolchain -- run `pros make` first.

---
(older notes below)

# camera_test v5 (Nov 28 2026) -- LINKS 701 camera + ARM-MARKER auto-calibration bench test (PROS 4)

1. `pros c new camera_test`, replace `src/main.cpp`, copy the MAIN robot's `include/tracker/` into `include/`
   (a copy is included here -- keep it identical to the match program's), `pros mu`, `pros terminal`.
2. Keep the old forearm decals (measure where they are -> OLD_DECAL_* in config.hpp). Print LINKS_arm_markers_letter.pdf (colour laser, matte, 100 %). Glue the BRACE PANEL on the brace top (against the
   LEFT plate, flush with both brace ends) and the STRIP on the LEFT plate's inner face (bottom edge on the brace,
   starting at the brace's axle-2 end).
3. Colours -> config.hpp VISION_COLORS (r, g, b, hue range, saturation range per colour). Copy them from the old VEXcode
   project's "aivision::colordesc" lines, or teach in the VEXcode AI Vision Utility under real lighting. `pros terminal`
   shows at start-up what the sensor held from the LAST program (run the VEXcode program first) and what was loaded.
   RIGHT = colour view: box counts per colour; UP/DOWN = hue range +/-2, X = saturation range, live; paste the printed rows.
4. pot_test first: ARM_RAW_AT_LEVEL taught with a phone level (a pot LEVEL error becomes a camera error).
5. Robot still, nothing near the arm: press A. The arm visits -10 / 0 / +10 / +20 deg; ~12 s later the terminal prints
   `AUTOCAL ok` and this corner's CAL_RIGHT_*/REF_RIGHT_* (or _LEFT_) lines -> paste into config.hpp, USE_DECAL_REF true.
   Move the camera to the other corner, set CAM_SIDE, rebuild, press A again -> paste the other block too.
6. R1 (arm to CAMCHECK): 12/12 markers (8/12 if the old decals are too thin to be seen), "model err" ~1 px, sd numbers small. Bump the camera 2 deg: dYaw/dPitch follow.

Controls (this program only): A auto-calibrate | B forget session cal | R1 arm to CAMCHECK | R2 manual | L1/L2 arm |
X CAL dump | Y hold | RIGHT colour view | LEFT colour ON/OFF A/B test | UP/DOWN table tag.
Terminal lines: AUTOCAL (sweep + result + paste block), DECAL (self-check solutions), AB (A/B test), CAL (table tags).
If A fails: "too few blocks" -> camera aimed too far out (needs >= ~20 deg inward) or colours not taught;
"blocks do not fit" -> wrong CAM_ROLL sign (try -90), wrong CAM_SIDE, or pot LEVEL far off.
