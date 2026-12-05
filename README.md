# ir_test v5o (Dec 5 2026): + CAPTURE for IR tuning
LEFT held 1 s, ROBOT ON BLOCKS: wheels run 0, +2000, +4000, +6000, +8000, -4000 mV (3 s each), first with the receivers
in DIGITAL mode, then ANALOG; both raw readings + the counter's counts/flicker are recorded every 1 ms (~36,000 rows,
~40 s). Saved to /usd/ir_cap_<ms>.csv on the Brain's SD card; no card -> printed to the terminal between
'==== IR CAPTURE BEGIN' and 'END' (start `pros terminal > ir_capture.txt` first). Any button aborts (wheels stop).
CSV: mode(D/A),step,cmd_mv,t_ms,rawL,rawR,countL,countR,flickL,flickR. Upload the file here for analysis.

# ir_test v5n (slot 4)

## Dec 4 2026 update
Feeds the new counter real time (pros::millis()) so the flicker / 43-rpm limits hold if a poll runs late; shows
'flick' (ignored changes) per wheel and the max edge rate; X also zeroes flicker; CSV gains flickerL,flickerR at
the end; port comment corrected (Smart 2 left, Smart 1 right reversed). Title line 'IR TEST v5n'.

All five programs ship the SAME include/tracker/ (from the PROS branch, Dec 4 2026 16:50, commit 8d5fde8):
Dec 2026 pot tables (set 3, arm pot rubber-banded: arm level 2580.5, up 1126.5, bottom 4014; FlapJack level 1339.5,
down 40, up 2794.5; band flip 2326 ~ +15.7 deg; FlapJack stops at 5 arm positions), the 43-RPM IR counter, the
per-decal AI Vision colour sets, drive ports LEFT = 2 / RIGHT = -1. Keep include/tracker/ identical in every program:
after pasting new numbers into one config.hpp, copy that file into the others.
Each folder is a complete PROS 4.2.3 project with its own name + Brain slot: open it, `pros make clean`, `pros mu`.
Syntax-checked against the PROS headers with g++ (Dec 4); not built with the ARM toolchain -- run `pros make` first.

---
(older notes below)

# ir_test v5 (Nov 28 2026) -- LINKS 701 IR wheel-encoder bench test (PROS 4)

`pros c new ir_test`, replace `src/main.cpp`, copy the MATCH program's `include/tracker/` into `include/`, `pros mu`,
`pros terminal`. Uses config.hpp ports / stripes / wheel size / IR_ANALOG and the SAME edge counter
(tracker/ir_counter.hpp) as the match program. ROBOT ON BLOCKS for Y / UP / DOWN.

Controls: A = DIGITAL <-> ANALOG (live) | X = zero counts | B = re-learn analog span | Y (hold) = both wheels at
4000 mV | UP (hold) = LEFT wheel only | DOWN (hold) = RIGHT wheel only | left stick = slow drive (40 %) |
RIGHT = print the config.hpp line (IR_ANALOG) + spans seen.

Pass: one hand revolution = 48 counts (2 x 24 stripes) on that side only, repeatably (+-1); UP moves only LEFT,
DOWN only RIGHT; Y held: left/right edge rates within a few %; floor: a taped 60 in reads 59-61 in on both sides.
If DIGITAL raw never changes while a wheel turns but ANALOG shows a span of several hundred, set IR_ANALOG = true.
Laptop check of the counter: links_vision/test/ir_counter_test.cpp.
