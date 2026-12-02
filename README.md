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
