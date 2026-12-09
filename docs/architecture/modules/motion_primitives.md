# motion_primitives

Three basic moves: a straight run along a held heading, an in-place turn, and a quarter-circle arc. Pure logic in
`include/motion/MotionPrimitives.h`, tested by `test/unit/test_motion_primitives/` against the simulated
plant in `test/support/sim.h`.

## Interface

A primitive is begun, then stepped once per tick; the step writes the `MotionTarget` and returns
a `MoveStatus` (`Running`, `Done`, `Stuck`). It never touches the motors.

- `Straight` - `straightBegin(s, fb, distMm, vMax, vEnd, headingRef)`,
  `straightExtend(s, addMm, vEnd)`, `straightRetarget(s, targetMm, vEnd, accel)`,
  `straightStep(s, plan, fb, trimDeg, dtMs, out)`. `trimDeg` is added to the held heading.
- `Turn` - `turnBegin(t, fb, targetHeadingDeg, deltaDeg)`, `turnStep(...)`. A 180 is ambiguous
  from the headings alone, so both are given.
- `Arc` - `arcBegin(a, entryMm, refMm, refSpeedMmS, speedMmS, radiusMm, startHeadingDeg, sweepDeg, rampFrac)`,
  `arcStep(a, plan, fb, dtMs, out)`; `ArcParams` (`on`, `speedMmS`, `radiusMm`, `chainMax`, `rampFrac`) is the
  setting.
  `straightBeginFrom(s, refMm, refSpeedMmS, distMm, vMax, vEnd, headingRef)` begins a straight from a
  reference already running (the move after an arc).
- `PlanParams` - accelerations, rates, tolerances, settle time, stuck detection. From
  `spec/tuning/Motion.h`: `ACCEL_MM_S2`, `TURN_RATE_MAX_DPS`, `TURN_ACCEL_DPS2`, `STEP_TOLERANCE_MM`,
  `TURN_TOLERANCE_DEG`, `TURN_SETTLE_MS`, `PROGRESS_MIN_MM`, `PROGRESS_MIN_DEG`, `PATIENCE_MS`.

## How it works

Both profile a reference (`refMm`, `refAngleDeg`) with [motion_profile](motion_profile.md) and
hand [motion_control](motion_control.md) the reference, not the measurement.

- **Straight:** begins at the measured speed. `Done` when the profile has stopped and the robot
  is within `stepToleranceMm` (`vEnd == 0`), or when the reference passes the target in the
  direction of travel (`vEnd > 0`). Distances are signed, so a move can run in reverse.
- **Turn:** once the profile has stopped within a degree of its sweep, aims at the absolute grid
  heading. `Done` after staying within `turnToleranceDeg` for `turnSettleMs`. Holds the odometer
  position while pivoting.
- **Arc:** the speed reference holds the arc's speed (the move in brakes to it); the heading reference
  sweeps with the distance the *odometer* has driven since `entryMm`, and the yaw rate is speed / radius
  while it is inside the arc, so a robot behind its reference at the entry holds its heading until it
  arrives, then turns on the path. `Done` when the odometer is round; `out.rolling` is set, so the
  controller uses the rolling yaw feedforward. It is also `Stuck` when the gyro heading is more than
  `ARC_STUCK_HEADING_DEG` (30) from the arc's reference: a robot held by a wall turns its wheels and the odometer
  says the arc is round. [0039](../decisions/0039-corners-as-arcs-in-the-fast-run.md).
  With `rampFrac` above 0 the turn rate rises linearly over that share of the arc, holds, and falls over the
  same share at the end, instead of jumping to speed / radius; the arc is made longer (`targetMm`) so that it
  ends on the circle's end point and heading. On the bench at 300 mm/s (2026-12-09) a share of 0.4 held the
  heading within 4.7 deg, against 13 deg behind at the entry with the plain circle.
- **Stuck:** there is no time limit per move. A move is `Stuck` when its error has set no new low
  (by `progressMin`) for `patienceMs`. Time within one `progressMin` of the tolerance is not
  counted and does not reset the count, so an oscillation that sweeps through the target still
  runs out. `straightExtend` restarts the count: the finish line moved. A robot shoved back must
  be back within `patienceMs`.

## Invariants

- `straightRetarget` never puts the finish line inside the reference's braking distance
  (`(v^2 - vEnd^2) / 2a`): the move brakes as hard as the plan allows rather than run through the
  line and come back. A line already nearer is left where it is.
- A move's length and speed cannot make it `Stuck`; a slow robot that keeps closing the gap runs
  on. Nothing bounds the time of a run ([0022](../decisions/0022-no-run-ends-on-time.md)).
- `patienceMs == 0` turns the detector off.
- Only a turn sets `MotionTarget::pivot`.
- The first step after a begin sets `MotionTarget::newMove`; `straightExtend` and
  `straightRetarget` do not.
- A turn goes the way `deltaDeg` says, within +-180.

## Status

Host tests, closed loop against a plant with first-order wheel lag and no slip, deadband or
sensor noise. Arcs ran clean on the robot at 175 mm/s (2026-12-08); the faster levels of the fast run's ladder (225 to 350 mm/s) are not run.
