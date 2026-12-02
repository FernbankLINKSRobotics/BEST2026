# pot_test v5 (Nov 28 2026) -- LINKS 701 potentiometer bench test (PROS 4)

`pros c new pot_test`, replace `src/main.cpp`, copy the MATCH program's `include/tracker/` into `include/`, `pros mu`,
`pros terminal`. Same config.hpp, raw->degree tables, ground-referenced FlapJack, FlapJack stops, pinned-end
protection and controller as the match program. Nothing moves at start-up.

Controls: L1/L2 arm, R1/R2 FlapJack (MANUAL = voltage, CLOSED = move targets) | A = closed-loop HOLD here / back to
manual | B = STOP | UP/DOWN = choose item | X+RIGHT = STORE item | RIGHT = GO TO preset (from above) | LEFT = GO TO STOW
| X+LEFT = print the paste block | Y (hold) = gear-play meter (wiggle the pot gears; prints min..max on release).

Items: presets STOW, PLATE_CHECK, DOOR_OPEN, TOP3_BREAD, MEAT_L2, LEVEL1, AUTO_CARRY, AUTO_PLACE, AUTO_RELEASE;
capture points CAL arm+FJ LEVEL | CAL arm UP, FJ level | CAL arm BOTTOM, FJ level | CAL arm level, FJ DOWN |
CAL arm level, FJ UP | CAL arm full BACK, FJ UP | START pose | STOP FJ lowest | STOP FJ highest (the STOP items
go to whichever of back / up / level / bottom the arm is nearest).
Order: capture the CAL points (phone level / square), X+LEFT, paste into config.hpp, REBUILD, then teach presets --
degrees on screen always come from the config.hpp tables.
Screen: raw + degrees + targets + allowed FlapJack range; END = pot pinned at 10 / 4095, POT! = unplugged,
RUN! = motor direction backwards (stopped). CSV lines: POT,ms,armRaw,fjRaw,armDeg,fjGround,armMv,fjMv.
