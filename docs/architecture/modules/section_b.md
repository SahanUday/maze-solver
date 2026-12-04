# section_b

Section B's maze: explore from the entry tile until a stop source says "finish", then prove that the
path to it is the shortest. Pure logic in `include/mission/SectionB.h` and `FinishSource.h`, run by the
mission manager as the parts `BEntry`, `BExplore` and `BProve` ([mission_manager](mission_manager.md)).
Tested without a world in `test/unit/test_section_b_proof/` and in the host world's Section B preset in
`test/integration/test_section_b/`. It uses the same explorer as Section A ([cell_explorer](cell_explorer.md)) on
the start-relative 17x17 map of [0014](../decisions/0014-explore-section-b-in-a-start-relative-map.md) and
[0019](../decisions/0019-section-b-worst-case-map-and-fold-for-planning.md), and the proof of
[maze](maze.md) (`explorerProof`, costed by `ROUTE_COST`). The parts are cut in
[0016](../decisions/0016-cut-the-run-into-parts.md).

## Interface

- `FinishSource` (`FinishSource.h`) - what says the robot is on the finish: a plain function pointer
  `told(ctx, perception)` and its context, in `MissionParams::finish`.
- `finishOnWhite`, `finishOnWhiteSource()` - the robot's detector, which `missionParams()` plugs in: the
  array has run over white for `FINISH_WHITE_MIN_MM` without a break (`Perception::whiteRunMm`,
  [floor_pattern](floor_pattern.md)). Where the tile is placed does not matter
  ([0026](../decisions/0026-finish-on-a-long-white-run.md)).
- `SectionB` - the state: whether the finish is known and its map tile, the proof's step, the edge being
  looked at and its tries, how many looks, the length proved.
- `sectionBEnter(sb, ce, fb, closeBehind)` - begin the map on the tile the robot stands on (North is its
  heading). `closeBehind` marks the edge behind it a wall: it came through the bridge's opening, which
  is no way into the maze.
- `sectionBExploreStep(sb, ce, params, finish, perception, target)` - one tick of the exploring. Returns
  `BStatus::Done` when the finish was told and the robot stands on its tile (its map tile is
  `sb.finish`), `Fault` (`sb.fault`) or `Running`.
- `SectionB` is a `ProveT<SECTION_B_SIZE_TILES>` ([prove](prove.md)).
  `sectionBProveStep(sb, ce, params, perception, target)` - one tick of the proof (`proveStep`). Returns
  `BStatus::Done` when the proof is over (`sb.proved` is the length, or 0 if it ended unproved or there is no finish),
  `Fault` (`sb.fault`) or `Running`.

## How it works

**BEntry** begins the map with the edge behind the robot closed, and ends at once. It does not move: how the
robot gets from the line onto the tile is #60.

**BExplore** is `cellExplorerStep`. While it steps, each tick it asks the finish source; when it says
"finish" the explorer is asked to stop on the tile it is heading for, as the marker is in Section A. The
marker is not watched: the entry tile has one on it and it is not a goal. The source is asked only
once the array has been off white since the exploring began (`SectionB::finishArmed`, set when
`Perception::whiteRunMm` is 0): a white run carried in from the line's board is not the finish's. With no source plugged in the
search ends when every reachable tile has been entered (`wallsOnly`) and no finish is known; with one
that never says so the search ends in `NoRoute`, after the rescans.

Exploring and proving both reverse where the way on is straight back, instead of turning round
([cell_explorer](cell_explorer.md), `BackOut`): the finish and the tiles the proof looks from are
often dead ends.

A rescan forgets every wall. The explorer's caller puts the closed edge back after it, or the explorer
would take the tiles outside the maze for unvisited ones and drive out of the opening.

**BProve** runs after the finish, by the route cost of `spec/tuning/RoutePlan.h` ([0035](../decisions/0035-cost-the-route-by-a-model-chosen-in-the-spec.md)): the proof loop of [prove](prove.md) from the entry tile to
the finish, with no time limit of its own.

## Invariants

- The marker is never watched in these parts.
- The edge the robot came in through is a wall on the map for the whole run, rescans included.
- Only the manager calls the motion controller; these functions fill a `MotionTarget`.

## Limits

- **A part placed alone has no closed edge.** `BExplore` as the first part begins the map where the robot
  stands and cannot tell the bridge's opening from an exit of the maze: it can drive out through it
  before the finish is found, whenever the opening becomes the nearest unvisited tile. The proof's
  placements ([maze](maze.md)) do not bound the explorer. Section B alone is run from `BEntry`.
- **The route cost is `TileCount`.** `Time` is built and waits for the robot's measured motion times (#54); the
  mission tests that compare the proved length with the fewest tiles hold for `TileCount` and
  `TilesThenTurns`.
- **Any 80 mm of white is a finish.** Nothing else in Section B is known to be that long a white
  ([0026](../decisions/0026-finish-on-a-long-white-run.md)).
- **Host only.** Marker B's sizes in the Section B preset are those of A until it is measured (#54).
  The finish tile's white was read on the robot (2026-11-27); the whole of Section B has not run there.

## Status

In the Section B preset, from every corner and either opening, on two seeded 9x9 mazes: the robot
explores from the entry tile, stops within 40 mm of the finish tile's centre with no wall contact and
never leaves the maze, and the path it holds after the proof is as long as the generator's own shortest
path, without turning round in a dead end it drove into. The longest of those 16 runs needs about
475 s (explore 62-341 s), just inside the officials' 8 minutes, which the firmware does not enforce.
The finish is found by the robot's own detector from the simulated IR readings of the measured tile
(215 mm of white in its tape edge). `BExplore` alone (facing the finish from a tile next to it), no source, a source that is never told
(`NoRoute`) and a turn that cannot move (`StuckTurn`) are each tested. The proof's choices (the edge's
other side, the unproved end, a cut route, a silent edge and when it turns) are tested without a world.
