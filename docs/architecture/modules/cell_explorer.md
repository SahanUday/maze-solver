# cell_explorer

Explores a maze cell by cell: stand and read the walls, turn to the tile the planner picks, drive
it. Pure logic in `include/mission/CellExplorer.h`, generic in the maze size (`CellExplorerT<N>`,
over [maze](maze.md)'s `ExplorerT<N>`; `CellExplorer` is the Section A one). It is tested through
the Section A mission (`test/integration/test_section_a/`). It joins the planner ([maze](maze.md)), the cell
step ([step_cell](step_cell.md)), the turn ([motion_primitives](motion_primitives.md)) and
[perception](perception.md); the decisions are
[0009](../decisions/0009-explore-in-a-start-relative-map.md),
[0015](../decisions/0015-split-the-section-a-mission.md) and
[0025](../decisions/0025-back-out-of-a-dead-end.md).

## Interface

- `CellExplorerT<N>` - the state: the `ExplorePhase` (`Sense`, `Turn`, `Step`, `BackOut`), the map,
  the `StepCell`, the `Turn`, the votes and the counters (`backOuts`: tiles reversed).
  `cellExplorerReset(ce)`.
- `CellExplorerParams` - `StepCellParams` and the explorer's limits (`senseMs`, `frontTries`,
  `rescans`, `resumes`, `turnRetries`, `maxBlocked`, `stuckAcceptMm`, `backOut`, `backMaxTiles`, `wallsOnly`, `dtMs`),
  at their `spec/tuning/CellExplorer.h` values.
- `cellExplorerStart(ce, fb)` - begin from where the robot stands: map North is its heading now.
- `cellExplorerStep(ce, params, input, perception, target)` - one tick. Fills the `MotionTarget`
  (the caller owns the motion controller) and returns an `ExploreStatus`:
  `Running`, `Explored` (every reachable tile entered, `wallsOnly`), `AtTarget` (standing on the tile
  `cellExplorerDriveTo` was given), `Stopped` (standing on the tile a stop was asked for), `Braked` (a stop that braked at once, wheels still) or `Fault` (`ce.fault`:
  `NoRoute`, `StuckTurn`, `StuckStep`, `TooManyStops`, `TargetUnreachable`, `MapMismatch`).
- The caller's say in what ends the search: `cellExplorerStopHere(ce)` asks for a stop on the tile the
  step is heading for, and `ExploreInput` says each tick whether a stop brakes at once
  (`brakeOnStop`), whether one is due only once the step has ended (`lateStopOffer`; the explorer
  sets `lateTaken` when it takes it), and whether one may be due a little farther on
  (`creepOffer`, `creepToMm`): a step that ends short of `creepToMm` carries on to it once, the
  front's stop still holding, for the stop to be asked on the way.
- `cellExplorerContinue(ce)` - after a stop, go on exploring from the tile (clears the stop and the
  drive-to mode and begins to sense). `cellExplorerEdgeToNew(ce, dir)` - the edge is not a known wall
  and leads off the map or to an unvisited tile: a candidate for the way out of the marker's tile.
- `cellExplorerDriveTo(ce, target, checkHere)` - head for map tile `target` over checked edges instead
  of exploring. Call it standing on a centre, after `Explored` or `AtTarget`, or after `Stopped` once
  `cellExplorerClearStop(ce)` has cleared the stop (the proofs do). It lasts until the next reset or
  `cellExplorerContinue`. `checkHere` (a map kept from an earlier run): the first reading, before the
  robot moves, must agree with the map, or the drive ends in `MapMismatch`.
- `cellExplorerClearStop(ce)` - forget a requested stop (`stopHere`, a decided or late stop, braking)
  so the explorer can go on from the tile it stopped on.
- `cellExplorerBeginTurn(ce, fb, dir)` and `cellExplorerTurnStep(...)` - a turn the caller starts
  (the marker exit uses it), with the same retries.
- `cellExplorerEdgeOpen(ce, dir)`, `cellExplorerHeadingRef(ce)` - the map's view of the tile the
  robot is on, and the gyro heading square to the map's current direction.
- The fault codes (`MissionFault`) are in `mission/Fault.h`.

## How it works

- **Sense:** stand still for `senseMs` and vote on the three walls. The explorer records what was
  heard (a wall only if heard and present) and plans.
- **Turn:** face the planned tile, then Sense again: the new front may be an edge nothing has
  looked at. A turn that jams (no progress, or the motors stall pushing:
  `cellExplorerTurnJammed()`) creeps `turnFreeMm` along the heading it reached and turns again,
  `turnRetries` times, then `StuckTurn`. Part way round, a rear corner (110 mm from the axle) presses
  on the wall behind or the side away from the turn, and forward moves it off both; the last retry
  backs instead, for a front corner
  ([0027](../decisions/0028-creep-clear-of-a-jammed-pivot.md)).
- **Step:** drive one tile. The step reads the walls of the tile ahead 50 mm before its centre;
  there the explorer moves into it, records them and plans. A tile straight on is rolled through
  (`stepCellContinue`), anything else stops on the centre and the planner turns.
- **BackOut:** the way on is straight back, and the robot stands on the way of the last step, not
  turned since (a dead end, mostly). With `backOut` it reverses a tile
  ([step_cell](step_cell.md), `stepCellBeginBack`) instead of turning round. The map moves back a tile
  facing the same way (`explorerRetreat`), and the explorer plans from there without reading the walls
  again: if the way on is still straight back it reverses the next tile, as far as the tiles that step
  covered and no more than `backMaxTiles` in a row. This holds at the start of a drive to a tile too,
  so Section B's proof leaves the finish in reverse. Not after a step cut short or one without a
  verdict. A stuck reverse is accepted within `stuckAcceptMm` standing still, otherwise `StuckStep`;
  wheels held hard well short of the end are cut by the motion controller first (`Stall`)
  ([0025](../decisions/0025-back-out-of-a-dead-end.md)).

**Drive-to-tile mode** (`cellExplorerDriveTo`) runs the same Sense, Turn and Step; only the next tile
differs. It comes from `explorerRoute` ([maze](maze.md)): the shortest path over checked edges,
keeping out of the map's start tile (Section A's START, Section B's entry tile) when another way
exists, and with `CellExplorerParams::keepOutOfStart` never entering it (the planner and the route
refuse it instead of falling back to it; the proof and `AExit`'s way back set it, [prove](prove.md)). The rules say only that re-entering "the START tile" before the FINISH aborts the attempt, so
the entry tile is avoided too. The way ahead is a checked edge, so a silent front is not retried or
peeked at, and a centre on a straight route is rolled through. The walls are still read and recorded
on the way, and a new wall changes the route. On the target tile the explorer stops on the centre and
returns `AtTarget`. With no checked path it faults with `TargetUnreachable`, with no rescan.

**The start check** (`checkHere`, [0036](../decisions/0036-check-the-start-tile-against-a-kept-map.md)).
A map kept from an earlier run is read back with the robot on its start tile facing its North. The
first Sense of the drive, before recording anything, compares its votes with the map
(`explorerAgrees`, [maze](maze.md)): each edge both heard and looked at on the map must be as the map
has it; one that is not, or no edge to compare, ends the drive in `MapMismatch` where the robot
stands. It is the same for Section A's map and Section B's. The start orientation is the same in all
three trials, so the map is never turned.

**On a kept map** (`cellExplorerDriveKept(ce, target, freezeMap, checkHere)`; [kept_run](kept_run.md),
[0038](../decisions/0038-the-safe-run-verifies-and-the-fast-run-trusts.md)). The same mode, but the next tile
comes from the cheapest way by estimated time (`explorerPlanRoute`, [maze](maze.md)), searched at each stop and
only followed (`explorerRouteNext`) while the robot rolls: where it cannot be followed, a wall just written
across it, the step ends on the centre and the way is searched again. With `freezeMap` the walls read are not
written; the steps and stops are otherwise the same. `edits` counts the times a reading turned an edge the map
had looked at the other way: on a kept map, the safe run's corrections.

A requested stop (`cellExplorerStopHere`) means no wall or planner decides the centre any more: the
step ends on it, and the status is `Stopped`. With `brakeOnStop` the step brakes at once, wherever it
was going, and the status is `Braked` once the wheels have stood still `STOP_STILL_MS`.

### Arcs

With `step.arc.on` and a frozen map (a kept drive, by the quickest route), `cornerAfter` looks at the planned
route one tile past the next centre. A corner there is taken as an arc: the move rolls to its entry
(`arcPending`), `ExplorePhase::Arc` runs the quarter circle, and `finishArc` advances the map one tile, faces
the new direction and begins the leg out, or the next arc (`chainMax`). A move that a wall cuts short takes no
arc. The turn into the target tile is never an arc: the robot stops on the corner's centre, pivots and drives
the last tile with the side walls centring it, since from the marker's tile it goes straight on over the gap
from where it stands. `cornerWallAhead` tells the step whether the corner tile has a wall straight on to
place the entry by. The corner tile's walls are not read; the map is not written in any case
([0039](../decisions/0039-corners-as-arcs-in-the-fast-run.md)).

### Rules that keep the map true

- A front that stays unheard after `frontTries` looks is a wall in the sensor's dead zone (below
  ~114 mm from the axle): it is recorded as one, not driven at. Unless the way is settled another
  way, which a tile open to nothing needs: an edge a side sensor measured open on the way in
  (`openHeard`), an edge the right-hand sensor found open after a quarter turn to look at it
  (`peekedOpen`: a side sensor has no dead zone), or a cell already entered
  (`explorerAheadVisited`). A silent front through a sampling window, once the sensor has worked,
  is also open.
- A verdict from a step that was cut short is not taken. After such a stop the robot stands and
  looks: with no wall ahead the step is resumed to its planned centre (`resumes` times), with
  one the explorer is put where the odometer says (`stepCellCells`, `explorerRetreat`).
- No route: the map is forgotten and explored again up to `rescans` times (a wall that was only a
  bad reading is the likeliest cause), then `NoRoute`.
- More than `maxBlocked` cut-short steps in a run: `TooManyStops`.

## Invariants

- The explorer never touches `RobotState` or the motion controller; it reads `Perception` and fills
  a `MotionTarget`.
- Map North is the gyro heading at start, and map directions run clockwise where the gyro runs
  counter-clockwise: `gridHeading` is `h0 - 90 * dir`.
- The map's cell and the robot's agree at every stop on a centre: the tests check it.

## Status

Tested through the mission manager in a simulated arena (ray-cast walls, a plant with stiction,
encoder and gyro noise, ultrasonic dropouts and strays): see [mission_manager](mission_manager.md). The `Braked`
path is the way `AExplore` ends on the marker's tile, so every Section A run in those tests takes it. Ran on the robot at the mid-evaluation (tag `v0.1-section-a`) as
part of the Section A run, before the mission was split. The split changed no output on the host:
every tick of `test_section_a` and `test_run_loop` is the same before and after.

Backing out is tested in the host world, from all 60 starts of the photo maze, in a dead-end corridor
three tiles deep (with and without an opening, and with a limit) and in the 16 Section B runs through
the proof: the robot never turns round in a dead end it drove into, a step reversed whole ends within
8 mm along the way of where it began, and no reverse ends with a wall behind nearer than the body's
tail (`test/model/Chassis.h`, from CAD). Exploring every tile is quicker than with `backOut` off, and a
reverse held a little short of its end arrives while one held farther short faults. On the robot
(practice maze, 2026-11-27, walls only) one exploring run reversed three times, once over two tiles;
a longer reverse and wheel slip are untried
([0025](../decisions/0025-back-out-of-a-dead-end.md)).

Drive-to-tile mode is tested by exploring the Section A arena from four start tiles and driving to
the marker tile: it stops within 40 mm, touches no wall and does not cross START; with every checked
bit cleared the target is `TargetUnreachable`. It has not run on the robot, and its cost on the AVR
(up to four floods per tile) is not measured.

The start check is tested on a Section A map kept from an exploring run, from three start tiles, the
robot put back facing each of the four ways: as kept, it drives to the marker's tile; turned where a
side sensor hears an edge the map has otherwise, it ends in `MapMismatch` having moved less than
10 mm (turned where only the front differs, nothing is asserted: standing, the front may be silent).
On the robot it ran through the bench firmware's `ck` and `cc`, without driving to a target
([0036](../decisions/0036-check-the-start-tile-against-a-kept-map.md)).

An edge the robot drove over but no sensor heard open stays unchecked ([maze](maze.md)), so a route
over it is refused. A one-off simulator check (script not kept) found none: in 16 explorations, clean
and with 30 % dropped readings and 5 % stray echoes, every open edge between two entered cells was
checked. Of 45 noisy runs, 9 were refused, all because a false wall cut the target off (walls are
never erased). What the Section A return (A-02) does on `TargetUnreachable` is for that issue.
