# kept_run

The safe run and the fast run: the course driven on the maps trial 1 kept, nothing explored. Pure logic
in `include/mission/KeptRun.h` and the parts of the mission manager it switches ([mission_manager](mission_manager.md)),
tested by `test/integration/test_kept_run/` and `test_run_loop`. Why two runs:
[0038](../decisions/0038-the-safe-run-verifies-and-the-fast-run-trusts.md).

## Interface

- `MissionParams::kept` (`KeptParams`): `on`, `check` (the safe run), `freezeMap` (the fast run).
  `keptParamsSet(p, fast)` sets them with the run's parts (`AExit` to `BExplore`), speeds
  (`spec/tuning/KeptRun.h`) and the wall centring gain.
- `keptRunRead(ms, port)` - the maps in the EEPROM into a mission fresh from `missionReset()`: map A, map B,
  the marker's tile, the way out of it and the finish. False if either map is missing or damaged, or the
  marker, its way out or the finish was never found. Read straight into the mission: a copy would not fit the
  stack. `keptRunAdopt(ms, marker, run)` is the part that checks and sets the marker and the finish.
- `runLoopSelect(rl, mode)` and `runLoopPanelMode(rl, mode)` ([run_loop](run_loop.md)): the setting of the
  DIP bank sets the run up while it waits; a speed run without usable maps is shown to the panel as refused.
- `runSaveWriteBack(rs, on)` - the safe run saves the maps it corrected ([storage](storage.md)).
- `cellExplorerDriveTo(ce, target, checkHere, freezeMap)`, `CellExplorerT::mapFrozen` and `edits`
  ([cell_explorer](cell_explorer.md)).

## How it works

With `kept.on`, `resolveRange` runs `AExit` to `BExplore` (never the exploring or the proof parts).

1. `AExit` begins the explorer on the start tile (`cellExplorerStart`) and drives to the marker's tile over
   the kept map's checked edges (`ExitPhase::Return`), as it does after the proof; then turns to the way out,
   drives on over the strip and the gap and hands over to the line, all unchanged. The safe run checks the
   start tile against the map first.
2. `Line` and `BEntry` are the explore's. `BEntry` begins Section B's explorer on the entry tile; the kept map
   already holds the closed edge behind it.
3. `BExplore` drives to the kept finish tile (`cellExplorerDriveTo`) and ends there: `AtTarget` is `Done`, and
   with it the run. The safe run checks the entry tile against the map.

The safe run writes what it reads (a wall read where the map has an edge open is a correction; `edits`
counts them). The fast run's explorer does not write at all (`mapFrozen`).

## Status

Host: both runs reach the finish in a hand-built Section B and in the photographed Section A, and a map with a
wall missing is corrected by the safe run and then driven by the fast run. Robot (2026-12-07): the safe run
completed the whole course three times and saved one correction; the fast run at 300 mm/s and 700 mm/s^2
failed in Section B (see 0038), and has not run at the speed it is now set to (the safe run's).
