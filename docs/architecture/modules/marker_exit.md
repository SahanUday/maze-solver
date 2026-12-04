# marker_exit

From the approach marker out of the maze: tell the marker, find the way out of its tile (on the tile,
stopped), and later turn to it, drive on over the strip and the gap, and hand over to the line
follower. Pure logic in
`include/mission/MarkerExit.h`, tested through the mission manager (`test/integration/test_section_a/`) and
`test/unit/test_floor_pattern/` (`BridgeHandover`). Decisions:
[0010](../decisions/0010-finish-on-the-approach-marker.md),
[0011](../decisions/0011-leave-the-maze-onto-the-line-without-stopping.md) (the hand-over, not the
"without stopping"), [0015](../decisions/0015-split-the-section-a-mission.md) and
[0032](../decisions/0032-prove-section-a-and-stop-on-the-marker-tile.md).

## Interface

- `MarkerExit` - the state: the `ExitPhase` (`Stand`, `Turn`, `Approach`, `Return`), the floor pattern, whether
  the marker was seen (`atMarker`), where its box centre is, whether `AExit` turned to the way out
  (`sideExit`), whether the robot is standing to read it (`standing`) and its readings, the way out once
  found (`exitKnown`, `exitDir`, a map direction), the straight and the hand-over, and the map tile the
  marker is on (`tile`, `tileKnown`: `markerTileKeep()`, called where `AExplore` ends on it).
- `MarkerExitParams` - the marker's `PatternParams` and the approach (`approachSpeedMmS`,
  `noLineMm`, `handoverMinMm`, `handoverNoGapMm`).
- `markerWatch(me, perception, pattern)` - one step tick fed to the pattern; true on the tick the
  marker is told. `markerUnderWay(me, pattern, axleMm)` - the marker half crossed and not yet told,
  and where the axle must go for it to be told at the latest. `markerPending(...)` /
  `markerTaken(...)` - the marker under the array as far as the path goes, for a robot that stopped
  a little short of it.
- `markerExitBeginStand(me)`, `markerExitStandStep(...)` - stand and read the three edges; takes which
  of front, left and right may be the way out; returns an `ExitChoice` (`Wait`, `Front`, `Left`,
  `Right`, `NoWay`). `markerExitFound(me, dir)` keeps the choice.
- `markerExitBeginApproach(...)`, `markerExitApproachStep(...)` - drive on; returns an
  `ApproachStatus` (`Running`, `HandOver`, `NoLine`).
- `BridgeHandover` - when the array has been off the gap for `minMm` and sees the line.

## How it works

The floor sensor tells the marker: white, black, white under the array along the path
([floor_pattern](floor_pattern.md)), at the odometer position of the array's sensing line
(`IR_ARRAY_FORWARD_OFFSET_MM` ahead of the axle). It is fed only while stepping: a pivot at a centre
sweeps the array across the frame with the odometer standing still. The event comes as the far frame
reaches `MARKER_A_FAR_FRAME_MIN_MM`, about 15 mm before the robot's centre is on the marker's. A
step that ends while the marker is half crossed (`markerUnderWay`: near frame done, the array on the
box or a short far frame) carries on until it is told, as `BEntry` drives onto marker B
([bridge_entry](bridge_entry.md)): a hand-laid marker sits off the tile's centre, and on the team's
arena (robot, 2026-12-04) every step onto it ended 10-20 mm short of the telling, backed out of the
dead end and explored on. A stop short of it after that still counts (`floorPatternMarkerPending`:
near frame and box complete, far frame begun). Host-tested with the marker 20 mm off the centre
along and across the way out: from every start the robot stops on it within 19 mm along the way it
drove in; on the robot it then stopped on marker A.

`AExplore` stops on the marker's tile (the manager brakes at once when it is told) and always stands there:

- **Stand:** `senseMs` reading all three edges, sampled every other tick, a silent reading counted as
  the sensor's range (`US_RANGE_CAP_MM`). Candidates are the edges the map does not know as a wall and
  that lead off the map or to an unvisited tile (`cellExplorerEdgeToNew`): the edge the robot came by is
  not one. Of those, an edge whose median is under the wall threshold is a wall. Of the rest the way out
  is the one that heard the farthest: a tile's far wall is within 2.5 m, the room beyond the exit is
  not. A silent front ranks just below a silent side: a wall in the front sensor's dead zone is silent
  too, a side wall cannot be. Two as far as each other, or none, is `NoWay`: the mission faults with
  `NoLine` and does not guess. The manager marks the choice a wall on the map and keeps it
  (`markerExitFound`).

`AExit` then needs the map and the way out:

- **Return:** if the proof ended on another tile, back to the marker's tile over checked edges, keeping
  out of the start tile as `AProve` does (the explorer's drive-to-tile mode,
  [cell_explorer](cell_explorer.md)); when the tile is reached, the turn or the approach.
- **Turn:** if the robot does not face the way out, to it (the explorer's turn, with its retries).
- **Approach:** straight on at the line speed along the map direction, over the strip and the gap
  (`straightStep`, `FloorPattern` for the gap). The hand-over is at the first line view past the gap
  or, if no gap read as air (it did not on the robot: 915-1010 against the floor's 1009-1020), at a
  mixed line view `BRIDGE_HANDOVER_NO_GAP_MM` (230 mm) past the box's centre. No line within
  `noLineMm` of the box's centre is `NoLine`.

## Invariants

- The pattern starts afresh at the approach: what the array has seen so far belongs to the marker.
- A robot placed on the marker's own tile cannot finish there.
- `AExit` starts the turn or the approach only on the marker's tile.

## Status

Tested through the mission manager in the simulated arena: the straight exit, an exit to either
side, a marker tile with no way out, a gap that does not read as air, a line that never comes; and
`markerExitStandStep` on its own over a table of echoes (silent front, silent side, both sides open,
a side over a silent front, a silent exit beside an open side, all walls, two silent sides, an excluded
edge, dropped readings, nothing decided before `senseMs`). The stand and the choice are not run on the
robot, and the choice is the part that depends on what the sonar hears at the real arena's exit. Ran on the robot at the
mid-evaluation (tag `v0.1-section-a`) before the split; not run since.
