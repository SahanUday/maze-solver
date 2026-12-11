# line_profile

The line's shape as one run drove it, and how the fast run uses it: the speed each stretch can take, a
turn into a bend before the IR array sees it, and a sharp corner driven as one planned arc. Pure logic in
`include/motion/LineProfile.h`; used by `runLine()` in `include/mission/MissionManager.h`; saved with
the maps ([storage](storage.md)). Tests in `test/unit/test_line_profile/`, `test/unit/test_mission/`,
`test/unit/test_store/` and `test/unit/test_run_save/`. Why it is built this way:
[0045](../decisions/0045-the-fast-run-drives-the-line-from-a-record-of-it.md).

## The record

- `LineProfile` - `count` samples (at most `LINE_PROFILE_MAX`, 72: 4.3 m), each the heading every
  `LINE_PROFILE_STEP_MM` (60 mm) from where the line part began, relative to the heading there, in 2
  degree steps (`int8_t`).
- `LineProfileRec` - `lineProfileRecBegin(rec, distMm, headingDeg)` at the line part's start,
  `lineProfileRecPut(rec, distMm, headingDeg)` every tick: a sample for each step passed.
- The explore run and the safe run record the line as they drive it (at the explore's settings) and
  save it at the end ([storage](storage.md)): the explore at its first finish, the safe run when it ends,
  unless its record is much longer than the one kept (`lineProfileReplaces`).
  The safe and the fast run read it with the kept maps (`keptRunRead`). The boot prints it (`line: ...`).
- Distances along it are from where the line part began: where the array first had the line past
  Section A's gap. The odometer from marker A to there varies run to run with Section A's corners; from
  there on the record and the fast run agreed within about 60 mm (2026-12-09).

## How a run uses it (`LineProfileUse`, set for the fast run only)

Only a record an earlier run made is used, and only up to `lineProfileLengthMm(profile)`: past its end,
and with no record at all, the line is driven at its own settings, as one never recorded.

- `lineProfileUsable(profile, use)` - a record of two samples or more, and `turnDps` set. Otherwise the
  run records and uses nothing.
- `lineProfileSpeedCap(profile, use, alongMm, vMax)` - the line's speed: each 60 mm step ahead (to
  `aheadMm`) held to a turn of `turnDps` over its turn (no lower than `minMmS`), reached braking at
  `decelMmS2` from `earlyMm` before it; `straightMmS` elsewhere. A planned corner's steps are left to it.
- `lineProfileSteerAhead(profile, use, alongMm)` - the record's turn over the next `steerLeadMm`, at most
  `steerMaxDeg`, added to the follower's heading reference: it turns as the bend begins instead of once
  the array has seen the line run off.
- `lineProfileCornerRate(profile, use, alongMm, speed)` - where the turn ahead is `tightDeg` or more, the
  turn rate to drive at: the mission sets it as the yaw reference, `rolling`, and lifts `forwardOnly`
  (the inner wheel may slow as far as it needs) and the error slowdown there.
- `lineProfileCornerAhead(profile, use, alongMm, corner)` - the next sharp corner (`planDeg` or more
  within two steps, no more than `planMaxDeg` in all: 70 and 110 degrees, about a right angle, which
  is what the arc's radius fits): the run of steep steps (8 degrees or more each) turning one way; `atMm` where its
  heading is halfway round, `turnDeg` the turn from the step before to the step after.
  `lineProfileInPlanned()` - within `planBeforeMm` before it to `planAfterMm` past it.

## The planned corner

Inside a planned corner's window the record adds no turn-in and no turn rate, before the arc or after it:
the arc and the array take the corner, and the record may still show it ahead of a robot already round it.

In a sharp corner's window the line follower runs as ever until the array tells the corner: the line off
to the corner's side by `planTriggerErrMm`, or gone. A gentler or sharper turn than those two limits
is left to the follower, the speed cap and the turn-in. The mission then begins an `Arc`
([motion_primitives](motion_primitives.md)) of `planRadiusMm` at `planSpeedMmS` through the record's
`turnDeg`, from the heading it has. The array is `IR_ARRAY_FORWARD_OFFSET_MM` (86 mm) ahead of the axle,
so at the trigger the axle is that far short of the corner; an arc of that radius begun then is tangent
to both lines and ends with the array over the new one (a smaller radius waits the difference first). The
speed cap has the robot at the arc's speed `planBrakeMm` before the corner. When the arc is round, or
held up, the follower begins again, the line taken to be on the corner's side; its search finds it if
it is not in view. Each corner is taken once (`lineCornerDoneMm`).

## On the robot

2026-12-09, full course, fast run: the line went from 7.47 s (no record) to 6.13-6.24 s. The
right-angle corner, the only one the record shows as sharp (84-86 degrees right), took 0.9 s searching
before the planned arc; with it the robot turns it in one arc at about 300 mm/s. The tuning and the runs
behind each value (`KEPT_FAST_LINE_*`) are in [the tuning note](../../calibration/2026-12-09-fast-run-tuning.md).
