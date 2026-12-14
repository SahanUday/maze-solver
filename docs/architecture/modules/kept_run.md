# kept_run

The safe run and the fast run: the course driven on the maps trial 1 kept, nothing explored. Pure logic
in `include/mission/KeptRun.h` and the parts of the mission manager it switches ([mission_manager](mission_manager.md)),
its setup tested by
`test/unit/test_mission/` and `test/unit/test_run_loop/`, its driving checked on the robot. Why two runs:
[0038](../decisions/0038-the-safe-run-verifies-and-the-fast-run-trusts.md).

## Interface

- `MissionParams::kept` (`KeptMode`: `Off`, `Safe`, `Fast`). `keptParamsSet(p, fast)` sets it with the
  run's parts (`KEPT_RUN_PART_FIRST`, `AExit` unless set to test Section B alone, to `BExplore`), speeds and wall centring gain (`spec/tuning/KeptRun.h`) and a wall
  sampling lead lengthened towards the braking distance, up to `KEPT_SAMPLE_LEAD_MAX_MM`.
- `keptRunRead(ms, port)` - the maps in the EEPROM into a mission fresh from `missionReset()`: map A, map B,
  the marker's tile, the way out of it and the finish. False if either map is missing or damaged, the
  marker, its way out or the finish was never found, or a map has no checked way from its start tile to
  its goal (`keptRunDrivable`). Read straight into the mission: a copy would not fit the stack.
  `keptRunAdopt(ms, marker, run)` is the part that checks and sets the marker and the finish.
- `runLoopSelect(rl, mode)` and `runLoopPanelMode(rl, mode)` ([run_loop](run_loop.md)): the setting of the
  DIP bank sets the run up while it waits; a speed run without usable maps is shown to the panel as refused.
- `cellExplorerDriveKept(ce, target, freezeMap, checkHere)` ([cell_explorer](cell_explorer.md)),
  `explorerPlanRoute` and `explorerRouteNext` ([maze](maze.md)).
- The safe run's saving of what it corrected: [storage](storage.md).

## How it works

With `kept` on, `resolveRange` runs `AExit` to `BExplore` (never the exploring or the proof parts).

1. `AExit` begins the explorer on the start tile (`cellExplorerStart`) and drives to the marker's tile over
   the kept map (`ExitPhase::Return`), as it does after the proof; then turns to the way out, drives on over
   the strip and the gap and hands over to the line, all unchanged.
2. `Line` and `BEntry` are the explore's. `BEntry` begins Section B's explorer on the entry tile; the kept map
   already holds the closed edge behind it.
3. `BExplore` drives to the kept finish tile and ends there: standing on it is `Done`, and with it the run.

Both drives take the cheapest way by estimated time (`cellExplorerDriveKept`). The safe run checks the start
tile and the entry tile against the map, and writes what it reads (`edits` counts the readings that turned an
edge the map had looked at the other way). The fast run does not write at all (`mapFrozen`).

**When the safe run loses its way** (`driveToStep`, a wall written that leaves no checked way): it runs
Section A's or Section B's proof loop ([prove](prove.md)) towards the same goal, only until a checked way
from where it stands exists, and drives on. If the proof finds no way even through edges never looked at, a
wall on the map is wrong: once per drive, every wall is forgotten (`explorerForgetWalls`) but the edge the
course closes (Section A's way out, the way back onto the bridge), and it looks again. With nothing left to
look at, the run ends in `TargetUnreachable`.

The fast run takes its corners as arcs (`KEPT_FAST_ARCS`; 130 mm radius), also into Section A's marker tile
and Section B's finish tile (`KEPT_FAST_ARC_INTO_MARKER`, `KEPT_FAST_ARC_INTO_FINISH`), and takes its speeds
from one step of a ladder, `KEPT_FAST_LEVELS`, chosen by `KEPT_FAST_LEVEL` (cruise, acceleration, arc speed,
pivot rate and acceleration per level; [0039](../decisions/0039-corners-as-arcs-in-the-fast-run.md),
[0044](../decisions/0044-the-fast-run-climbs-in-levels-and-drops-the-stops-it-does-not-need.md)). The default
is level 6 (650 mm/s straights, 450 mm/s arcs, 1700 mm/s^2, braking at `KEPT_FAST_DECEL_MM_S2`); what each
level did on the robot is in [the tuning note](../../calibration/2026-12-09-fast-run-tuning.md). Compile-time
checks keep a level inside the wheels'
speed at 95% duty and its stopping distance inside the sampling lead and the tile after it.

It rolls off the marker's tile and over the gap at `KEPT_FAST_APPROACH_SPEED_MM_S` (450 mm/s), and over marker
B into Section B where its route goes straight on (`KEPT_FAST_ROLL_OFF_MARKER`, `KEPT_FAST_ROLL_INTO_B`;
[0045](../decisions/0045-the-fast-run-drives-the-line-from-a-record-of-it.md)). Its wall sampling lead may reach
the braking distance (`KEPT_FAST_SAMPLE_LEAD_MAX_MM`, 110 mm; the safe run's stays at
`KEPT_SAMPLE_LEAD_MAX_MM`, 55 mm, because it writes what it reads).

The fast run's maze moves drive on the wheels' feedforward as measured on the robot (`KEPT_FAST_FF_*`), set into
`MissionParams::control`; the line, and the drive from its end onto Section B's entry tile, keep the explore's
(`MissionParams::lineControl`).

Each kept run steers with its own heading and distance gains (`KEPT_SAFE_*` and `KEPT_FAST_KP_TURN` and
the like), set to the explore's until bench tests give better ones; the line keeps the explore's.

The fast run drives the line from the record the explore or the safe run saved
([line_profile](line_profile.md)): up to 650 mm/s on the straights, slowed for bends, a right-angle corner as
one planned arc. Past the record, or without one, it holds 450 mm/s
([0041](../decisions/0041-run-the-line-at-450-mm-s-with-the-speed-held.md)). Its settings are `KEPT_FAST_LINE_*`;
the safe run uses the line's own and records the line again.

## Status

Host tests cover the setup of the two runs and what they need from the kept maps. Robot (2026-12-09,
[the three trials](../../calibration/2026-12-09-three-trials.md)): explore, safe run and fast run in a row from
one start tile on the hand-built course, with no fault; the safe run took 62.0 s and the fast run 19.68 s.
Not run on the robot: another start tile or course, and the route costs, the line corner's angle limits and
the arrival rule as they are now.
