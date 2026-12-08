# mission_manager

The run, part by part. Pure logic in `include/mission/MissionManager.h` (with `Parts.h`, `RunStart.h`,
`MissionParams.h` and `Fault.h`), tested through `test/integration/test_section_a/` in a simulated arena and by
`test/integration/test_run_loop/`.
The parts are defined, and the reasons for the cuts given, in
[0016](../decisions/0016-cut-the-run-into-parts.md). Built parts: Section A's maze
([cell_explorer](cell_explorer.md)), the way out of the marker tile ([marker_exit](marker_exit.md)),
the line zone ([line_follow](line_follow.md)), the proof ([prove](prove.md)) and Section B's
maze, entered, explored and proved ([section_b](section_b.md); tested in `test/integration/test_section_b/`).
The manager owns the one motion controller they feed ([motion_control](motion_control.md)).

## Interface

- `Part` - `AExplore`, `AProve`, `AExit`, `Line`, `BEntry`, `BExplore`, `BProve`, in course order.
  `partBuilt()`, `partStartsAlone()` and `partUsesMap()` say what each is; `PartRange {first, last}` is
  which to run (the whole course by default). The enum is in `spec/tuning/Run.h`.
- `RUN_PART_FIRST`, `RUN_PART_LAST` (`spec/tuning/Run.h`) - the parts this firmware runs: `main.cpp` passes
  them to `runLoopInit()`. The whole course is the setting for the competition. To test one part or a
  stretch, edit the two constants and flash; no switch selects the parts. Put the robot where the
  first part expects it (the start tile for `AExplore`, on the line for `Line`). A first part after
  the last is a compile error; a selection that cannot run is refused at the start (`BadConfig`).
- `MissionManager` - the state: `stage` (`WaitStart`, `Running`, `Done`, `Fault`), the running `part`,
  `phase` as the status line numbers it, `fault`, the start latch (`RunStart`), the `CellExplorer`
  (Section A's map) with the `ProveT` `proveA` (Section A's proof, `Prove.h`), the `CellExplorerB` with its `SectionB`
  (Section B's map and proof), the `MarkerExit`, the `LineFollow` and the motion controller's integrals.
- `MissionParams::kept` (`KeptMode`), `keptParamsSet(p, fast)` - a run on the maps kept from trial 1: the
  safe run or the fast run. With it `AExit` begins the explorer on the start tile and `BExplore` drives to the
  kept finish tile ([kept_run](kept_run.md), [0038](../decisions/0038-the-safe-run-verifies-and-the-fast-run-trusts.md)).
- `MissionParams`, `missionParams()` - the part range, the explorer's and the marker exit's
  parameters, the controller gains and the line follower's, every one at its `spec/` value. The caller
  may set `parts`, `wallsOnly`, `proveKeepsOutOfStart` (Section A's proof keeps out of the start tile;
  `SECTION_A_PROVE_KEEPS_OUT_OF_START`, true) and `finish`, the stop source of Section B's exploring
  (`FinishSource`; the robot's white-run detector by default, [section_b](section_b.md)).
- `missionReset(ms)`, `missionFail(ms, code)` - the caller fails a run for a precondition it found
  missing (`NoImu`).
- `missionTick(ms, params, perception, go)` - one tick of a run: the start, then the parts.
  `missionStep(ms, params, perception)` is the same without the start latch, for a caller that sets
  `ms.start.started` itself. Both return the `DriveCommand`.
- `missionTakeHeadingFix(ms)` - degrees to subtract from the gyro heading
  (`headingSet(hd, hd.deg - fix)`), 0 when there is none. Call it every tick after the step.
- `RunStart`, `runStartTick()` - the start latch: the run begins the first time `go` is true. When to say
  `go` is the operator panel's ([panel](panel.md)).

## How it works

`WaitStart` holds the motors off until the run has started. Then the range is resolved and the first
part begins:

- `first` must be built and able to start alone, or the run is refused (`BadConfig`). On the kept maps
  (`MissionParams::kept`, [kept_run](kept_run.md)) it may be `AExit`, `Line`, `BEntry` or `BExplore`, and
  never an exploring or a proof part; `last` stops at `BExplore`.
- `last` is the last built part up to the one asked for. With `wallsOnly` (no line calibration) it is
  `AExplore`.

Each tick the running part is stepped and reports one of: `Running`, `Done` (the next part begins on the
next tick), `HandOver` (it ended while moving on, so the next part acts in the same tick) or `Fault`. When the last part of the range has
ended the run is `Done`: the drivers stay enabled at zero duty, which brakes the wheels
([motors](motors.md)), and the motion controller is not run, so a robot turned by hand to be placed for the
next trial is not driven back. A stalled controller is `Stall`,
except in a pivot of the explorer the running part uses: the motors are cut for that tick and the
explorer creeps clear and turns again (`cellExplorerTurnJammed`), `StuckTurn` once its retries are
used.
No run ends on time: the manager is given no clock, and the officials time the trial
([0022](../decisions/0022-no-run-ends-on-time.md)).

- **AExplore:** the explorer's phases ([cell_explorer](cell_explorer.md)). While it steps, the manager
  feeds the floor pattern; when the marker is told it asks the explorer to stop on the tile and brake at
  once (the step may already be rolling on through the centre). Standing on it, the robot keeps the map
  tile in `MarkerExit::tile` (`tileKnown`) and reads the three edges for the way out
  ([marker_exit](marker_exit.md)); it marks that edge a wall on the map, keeps its direction
  (`exitKnown`, `exitDir`) and ends. No edge to read, or two as good as each other, is the fault
  `NoLine`. It always stops: nothing hands over without one
  ([0032](../decisions/0032-prove-section-a-and-stop-on-the-marker-tile.md)).
- **AProve:** the proof of [prove](prove.md), the loop `BProve` runs, from the start tile to the marker's
  tile (`proveA`): it looks at the edges that could still shorten the path and ends where the last look
  left the robot, at once when none can. It never enters the start tile with `proveKeepsOutOfStart`.
- **AExit:** [marker_exit](marker_exit.md): back to the marker's tile if the proof ended elsewhere (over
  checked edges, as the proof drives), turn to the recorded way out (nothing if the robot already faces
  it), drive on over the strip and the gap. The first line view past the gap hands over. It refuses to
  start without a known way out (`BadConfig`).
- **Line:** `lineFollowStep`, fed the floor class; marker B is watched for meanwhile
  (`bridgeEntryWatch`). A lost line is searched for and then `LineLost` cuts
  the motors. Where the board ends onto Section B's floor (`OnFloor`) it hands over to `BEntry` without
  stopping; with `LINE_END_LOST_MM` above zero a line over on white floor ends it once stopped.

- **BEntry, BExplore, BProve:** [section_b](section_b.md). After `Line`, `BEntry` drives on to
  marker B's centre on the entry tile ([bridge_entry](bridge_entry.md); `entering`, the phase `Approach`), then begins
  Section B's map there with the edge behind it closed; as a run's first part it begins the map where
  the robot stands and ends at once. A drive that makes no progress is `StuckStep`, one that finds no marker `NoMarker`; `BExplore` explores until
  `MissionParams::finish` says "finish" and stops on that tile; `BProve` looks at the edges that could
  still shorten the path until it is proved or the next one is out of reach. As the first part, `BExplore`
  begins the map where the robot stands, with nothing closed; `BProve` carries on a map and cannot start
  alone.

`phase` is what the status line prints: the explorer's `Sense`, `Turn`, `Step` and `BackOut`
(reversing), the marker exit's standing (on the marker's tile, in `AExplore`) as `Sense`, its way back
(`Return`) as the explorer's phases and its turning as `Turn`, then `Approach`,
`Line`, `Done`, `Fault`. A corner taken as an arc is reported as `Step`. Section B's parts report the explorer's four, and `BEntry`'s drive from the
line `Approach`: the status line does not tell its exploring from its proof. The phase line also prints the part number.

## Invariants

- The manager never writes `RobotState`; it reads `Perception` and returns a `DriveCommand`.
- Only the manager calls `motionControlStep()`; the parts fill a `MotionTarget`.
- While a part runs and it has a map the robot holds still square to the map direction, otherwise on the
  heading it has. Once the run is `Done` nothing is steered.
- The marker is looked for only in `AExplore`; Section B's entry tile has one and it is not a goal.
- The way out of the marker's tile is a wall on the map from the moment it is told: no part of the
  explorer plans through it.
- Map A is saved where `AProve` ends, the robot standing still ([storage](storage.md)).
- A new `MissionPhase` is added last (`Approach`, `Line`, then `BackOut`), so the numbers logged for the
  older phases are unchanged.

## Status

Host tests against ray-cast walls, a plant with stiction, encoder and gyro noise, ultrasonic
dropouts and strays: all 60 starts of the photo maze reach the marker within 40 mm of its centre,
with no wall contact, the map position right and the way out found and marked; and from every start
and heading the proof is a cheapest route (by estimated time, [0035](../decisions/0035-cost-the-route-by-estimated-time.md)), the robot is back on the marker's
tile and on the line, in both settings of `proveKeepsOutOfStart`; random mazes with the marker on any
corner and the way out through either outer wall likewise (the proof may end unproved only when the look
it needs lies behind the start tile, kept out of); also with 30 % dropped readings and 5 % stray
echoes, a gyro scale 2 % off with 9 deg/min of drift, a wall in the front sensor's dead zone and an
obstacle held in front for a moment. Section A alone, the line alone (with the robot placed on it) and
selections that cannot run are tested in one table.

Ran on the robot at the mid-evaluation (tag `v0.1-section-a`), before the mission was split and the
manager added. On 2026-12-03 `AExplore` and `AProve` ran on it (with the explore phase of
[0032](../decisions/0032-prove-section-a-and-stop-on-the-marker-tile.md), since removed by
[0033](../decisions/0033-aprove-is-the-proof-and-aexit-goes-back-to-the-marker.md)): in two of three
runs the marker was told on the first pass and the robot stopped about 4-6 mm past the box's centre
(the third never told it, cause not found), the way out was found, and map A (proved length 7 on the
photo maze's layout) was saved in 153-199 ms and read back after a power cycle. On
2026-12-04 a run from START to Section B read the way out and `AExit` drove it onto the line. Not run
on the robot: `AProve` with edges to look at, and `AExit`'s way back to the marker. The array's distance ahead of the axle (`ARRAY_AHEAD_MM`) and the nose position in the
test world are assumptions.
