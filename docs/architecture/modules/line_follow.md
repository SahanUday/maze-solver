# line_follow

Following the black line on the white ramp and bridge tiles. Pure logic in `include/motion/LineFollow.h`,
tested by `test/unit/test_line_follow/`. It sits on the line
view ([line_view](line_view.md)); the mission manager ([mission_manager](mission_manager.md)) hands over to it at the
first line view past the gap ([floor_pattern](floor_pattern.md)), and hands over from it to `BEntry` where the board
ends onto Section B's floor ([bridge_entry](bridge_entry.md)).

## Interface

- `LineParams` - gains, speed, acceleration, slowdown, search rate and speed, lost timeout, end
  distance, held speed and its lag, extra duty when stuck, ramp incline, and the end onto the floor (`floorBlackMm`, `floorLongMm`, `floorGlitchMm`). Every value is in `spec/tuning/LineFollow.h` (`KP_LINE`, `LINE_SPEED_MM_S`, ...).
- `lineFollowBegin(lf, fb, alreadyOnLine)`, `lineFollowStep(lf, p, fb, view, floor, inclineCounts,
  dtMs, out)` - returns `Following`, `Searching`, `Ended`, `Lost` or `OnFloor`, and fills a
  `MotionTarget`. `floor` is the perceived floor class; the overload without it derives one from the
  view (no air). On `OnFloor`, `floorFromMm` is the axle's odometer where the array met the floor.

## How it works

With `LineParams::holdSpeed` (every run, [0041](../decisions/0041-run-the-line-at-450-mm-s-with-the-speed-held.md))
the reference position advances at the reference speed, within `holdLagMm` of the robot, and the distance loop
holds the speed; it starts again from the robot after a search, and the wound-up integrals are dropped once
(`newMove`) where it stops to search.

Held below `stuckSpeedMmS` for `stuckMs` while asked to roll, the follower adds duty (`boostDuty`, up to
`boostMaxDuty`) until the robot moves. It cannot help wheels that spin free.

For steering, the line error, filtered,
becomes a heading offset from the CURRENT heading (`KP_LINE`, `KD_LINE` on the error rate, clamped
to `LINE_STEER_MAX_DEG`), so bends are followed. With proportional gain alone this behaves like an
integrator and oscillates; the derivative term settles it (measured on a straight line: KP 0.3 +
KD 0.15 reached zero in 90-140 mm and held +-5 mm). On the competition arena those gains left the line
12-16 mm off the array's middle on average; they are now 0.9 and 0.3. The speed drops only past
`slowdownFromMm`. While the error is under `cornerErrMm`, steering may not slow a wheel below half the drive
(`forwardOnly`); a heading integral pointing against the error is dropped (`unwindTurn`).

- **Start zone** (`LINE_START_ZONE_MM`, 500 mm from the hand-over): the gap before the board and then plain
  white look like the board's end onto Section B. So there the line is never over and never searched for;
  out of view, the robot drives on along the heading it left Section A by. The line must be straight that far.
- **All black** under the array is never "lost": a lifted array at the ramp's crest, or bare floor.
  It carries on along the last heading, until the end onto the floor below takes it.
- **All white** is a lost line: it turns on the spot toward the side the line was last seen on
  (`LINE_SEARCH_RATE_DPS`, aiming 30 deg ahead) until a channel sees it, and is `Lost` after
  `LINE_LOST_TIMEOUT_MS`. On the ramp (nose-up slope above `RAMP_INCLINE_COUNTS`) an all-white view
  is not a lost line: a lifted array can read dark floor as white and white as dark. Off the board
  (below) it is still the floor's end.
- **End rule:** with `LINE_END_LOST_MM` above 0, a line gone for that far after it was seen is
  `Ended` and the robot brakes. It is 0 (off).
- **End onto the floor** ([0037](../decisions/0037-end-the-line-on-section-b-floor.md)): after the
  line, black (air counts as black: Section B's floor reads 1020-1023, `airAsBlack`) for
  `LINE_FLOOR_BLACK_MM` puts the robot off the board; the next all-white
  view (marker B's frame) or black running on to `LINE_FLOOR_LONG_MM` is `OnFloor`. The line coming
  back first clears it: a seam or a dip. The black is a `FloorRun` ([floor_pattern](floor_pattern.md)).
  The slope is not asked: the ramp up into Section B ends on the entry tile, so the robot is nose-up
  there. `OnFloor` rolls on along the last heading at the line's speed.

## Invariants

- A line that was never seen cannot end (`sawLine` gates it).
- `newMove` (zero integrals) is set on the first tick of a follow and on the tick it stops rolling.
- Below ~100 mm/s the wheels do not start: the follower is entered while rolling.

## Status

Unit tested. Tuned on the robot in PR #28 (straight line, 50 cm runs, bends at 130 mm/s); the
S-curve and the ramp itself were not part of that tuning. The end onto Section B's floor ran on the robot on
2026-12-04.
On 2026-12-08 four runs of four at 450 mm/s went from the line's start up the ramp into Section B; the line
was briefly lost at the sharp corner in each. The explore and the safe run have not been run end to end at
this speed ([0041](../decisions/0041-run-the-line-at-450-mm-s-with-the-speed-held.md)).
