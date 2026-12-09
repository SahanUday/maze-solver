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

The fast run takes its corners as arcs (`KEPT_FAST_ARCS`, on by default; 130 mm radius), also into Section B's
finish tile (`KEPT_FAST_ARC_INTO_FINISH`), and takes its speeds from one step of a ladder, `KEPT_FAST_LEVELS`,
chosen by `KEPT_FAST_LEVEL` (cruise, acceleration, arc speed, pivot rate and acceleration per level;
[0039](../decisions/0039-corners-as-arcs-in-the-fast-run.md),
[0044](../decisions/0044-the-fast-run-climbs-in-levels-and-drops-the-stops-it-does-not-need.md)). Level 0 ran
clean on the robot (350 mm/s, 600 mm/s^2, 175 mm/s arcs, 150 deg/s pivots, 2026-12-08); levels 1 to 3 are not
yet run, and the default is level 2 (500 mm/s, 300 mm/s arcs). Compile-time checks keep a level inside the
wheels' speed at 80% duty and its braking distance inside the sampling lead. The drive off the marker's tile
onto the gap approaches at `KEPT_FAST_APPROACH_SPEED_MM_S` (220 mm/s). Its wall sampling
lead may reach the braking distance (`KEPT_FAST_SAMPLE_LEAD_MAX_MM`, 110 mm; the safe run's stays at
`KEPT_SAMPLE_LEAD_MAX_MM`, 55 mm, because it writes what it reads).

The fast run's maze moves drive on the wheels' feedforward as measured on the robot (`KEPT_FAST_FF_*`), set into
`MissionParams::control`; the line, and the drive from its end onto Section B's entry tile, keep the explore's
(`MissionParams::lineControl`).

Each kept run steers with its own heading and distance gains (`KEPT_SAFE_*` and `KEPT_FAST_KP_TURN` and
the like), set to the explore's until bench tests give better ones; the line keeps the explore's.

The fast run has its own line settings (`KEPT_FAST_LINE_*`), set to the line's own: the speed held at 450 mm/s
([0041](../decisions/0041-run-the-line-at-450-mm-s-with-the-speed-held.md)). The safe run uses the line's.

## Status

Host tests cover the setup of the two runs and what they need from the kept maps. Robot (2026-12-07): the safe
run completed the whole course three times and saved one correction, **driving the way of fewest tiles**; since
then the way by estimated time, the looking for a way and the wall centring gain have not run on the robot. The
fast run at 300 mm/s and 700 mm/s^2 failed in Section B (see 0038) and has not run with its present speeds.
