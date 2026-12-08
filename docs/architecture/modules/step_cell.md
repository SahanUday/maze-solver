# step_cell

Drive from one cell centre to the next, reading its walls on the way, and drive such a move back. Pure
logic in
`include/mission/StepCell.h`, tested by `test/unit/test_step_cell/` in a simulated corridor.

## Interface

- `StepCellParams` - `PlanParams`, `WallParams`, and pitch, cruise speed, `sampleLeadMm`,
  `sampleWindowMm`, `frontStopMm`, `frontAgreeMm`, `anchorFilter`, `echoMs`, `blindMs`, `snapMm`,
  `snapGain`, `snapMinDeg`, `snapMaxDeg`, `backMaxOverMm`, and for tile boundaries `edge`,
  `edgeGateMm` (0 = off), `sideForwardMm`, `edgeBeamTan`, `sideFaceMm`, `pitchMinMm`, `pitchMaxMm`,
  `pitchGain`, which default to `spec/tuning/WallFollow.h` and `spec/measurements/`.
- `stepCellPitch(sc, params)` - the tile size the step plans with: learned from the boundaries, or
  `pitchMm` before any. `sc.boundaries` counts the boundaries taken.
- `stepCellBegin(sc, params, fb, headingRef)` - start a move to the next cell centre.
- `stepCellStep(sc, params, fb, view, dtMs, out)` - one tick; returns a `MoveStatus`.
- `stepCellContinue(sc, params)` - the next cell is straight on: roll through this centre.
- `sc.wallsReady`, `sc.walls` (`CellWalls`: front, left, right, and `frontHeard`, `leftHeard`,
  `rightHeard`, `unreliable`). A sensor that was not heard is reported as a wall; the flags keep
  "not heard" apart from "open" for a caller that records only what it heard.
- `sc.blocked` - the move ended short of its cell. `Done` with `blocked` is not an arrival.
  `stepCellCells()` gives the cells covered (the cells the move was planned through, less those whose
  centre is still half a tile or more ahead; after a stop on a wall's stop point, the cell it is in)
  and `stepCellRemainingMm()` the distance to the planned centre;
  `stepCellResume()` begins again toward that centre, for a stop that no wall explains.
- `stepCellTakeHeadingFix(sc)` - degrees to subtract from the gyro heading
  (`headingSet(hd, hd.deg - fix)`), and 0 when there is none.
- `stepCellBeginBack(sc, params, fb, headingRef, tiles)` and `stepCellBackStep(sc, params, fb, view,
  dtMs, out)` - reverse one of the `tiles` the last move covered, still facing the way it drove.

## How it works

`sampleLeadMm` before the target centre, the step has voted on the cell's three walls over the
preceding `sampleWindowMm` and raised `wallsReady`. `stepCellContinue()` extends the target one
pitch and the robot rolls through; **no answer stops it on the centre**, so a caller that never
answers is merely slow. Straight cells run without stopping and only turns stop.

A vote is present / open / no-echo per sensor. A wall is present when seen at least as often as
open. A sensor is heard when it had at least one present or open vote; one that heard no echo all
window counts as present and sets `unreliable` (a few missed echoes among heard ones do not).

### The wall ahead

A front echo is placed on the odometer (the position it was taken at plus its excess over
`frontStopMm`) and compared with the echo before it; two that agree within `frontAgreeMm` fix the
wall's stop point, so one stray echo cannot. That position is kept: when the sensor goes quiet (the
dead zone below ~114 mm from the axle, a dropout) the wall does not vanish. It moves the stop in
two roles:

- **Drift correction.** The cell's vote confirmed the wall: the centre is `frontStopMm` short of
  it, which cancels odometer drift. Believed only under half a pitch, and smoothed by
  `anchorFilter` (the front alternated 110 and 119 mm at a dead end).
- **Safety stop.** The wall's stop point is within the braking distance at the current speed plus
  one echo of travel (`echoMs`): the stop is pulled in by any amount, never out. Half a pitch or
  more sets `blocked`. At rest the trigger is `frontStopMm` itself.

`straightRetarget` never puts the stop inside the braking distance, so a late correction brakes
hard instead of reversing.

**Start.** A move that has no agreeing pair of echoes and no echo well clear of the stop point
(more than `sampleLeadMm` beyond it) is held at rest, waiting. If none comes within `blindMs` the
wall is taken to be in the dead zone: `blocked`, without moving. `blindMs = 0` turns the wait off,
for a caller that chooses to go blind on the odometer.

### Tile boundaries

The tiles are not one size ([0027](../decisions/0027-measure-tile-boundaries-from-the-side-walls.md)):
the step measures where each begins. Each tick both side readings go to a `SideEdge`
([wall_sense](wall_sense.md)). An edge, a side wall that ends or begins, is a tile boundary: the step
places it as the odometer has the axle on it, `sideForwardMm` on from the edge (the sensors sit ahead
of the axle), less the beam's reach on the wall's end for an end and plus it for a beginning (the
wall's distance from the sensor face times `edgeBeamTan`), less one refresh of travel (`echoMs`: the
sides pass through a three-echo median). A boundary within `edgeGateMm` of where the tile being driven
to was expected to begin moves the target to half a tile beyond it; the other side's edge of the same
boundary averages in. Farther off, it is something else (a post, a stray echo). Edges count only while
the move runs forward and before `wallsReady`: a later one would move a centre the walls were read for.

The spacing from the last boundary of the move, divided into whole tiles, moves the learned size
`pitchGain` of the way, kept within `pitchMinMm`..`pitchMaxMm`; it is kept across moves and used by
`stepCellBegin`, `stepCellContinue`, the reverse and the cell count. The wall ahead, when there is one,
still sets the stop.

### The heading frame

Along one wall mode (both walls, or one) the lateral error changes at the rate of the robot's
heading against the corridor, whatever the controller does. Over `snapMm` of travel a fitted line
gives that heading to about a degree, which puts the corridor in the gyro frame; its distance from
the grid heading is the frame's error (drift, scale, a turn that stopped short). `snapGain` of it
is handed back through `stepCellTakeHeadingFix()` and taken out of the steer's bias, which was
making up for it. Without this the bias is dropped at every turn and the error grows with the run.
A measured error over `snapMaxDeg` is not taken as the gyro's.

### Arcs

`stepCellBeginToArc`, `stepCellContinueToArc` and `stepCellBeginAfterArc` plan a move that ends `radius`
short of a corner tile's centre at the arc's speed (`arcApproach`), or runs the leg out of an arc. On an
arc approach the wall ahead moves the end either way from the first steady echo (a stop acts only once it is
within braking distance), and a side edge seen before the walls are sampled retargets to the entry rather
than the centre. Only the corner tile's own wall places the entry (`arcWallAhead`, which the explorer
clears where the kept map has that corner open ahead: the wall seen is then a tile or more beyond it), and
only within half a tile of the planned entry in all (`plannedMm`): the smoothed wall position, creeping out to
a farther wall, would otherwise pass a bound on each step and carry the arc a tile on, as it did on the
robot on 2026-12-08.
`stepCellCanBrakeToArc` says whether a corner found late can still be rolled into.

### Reversing

The length is what the last move really drove (`originMm` to here) divided by the tiles still to go
back, at most `backMaxOverMm` over the pitch. There is no least length, so a short move is not taken
back past where it began. With no tile counted it is the pitch. Unless the limit cut it, the last
tile ends where the move began, whatever the arena's tiles measure. The gyro holds the heading,
trimmed by the same `wallSteerTrim` and gains as a forward move, given the two sides swapped: backing,
a heading to the left carries the robot to the right. The steering's bias, the learned heading error,
carries from the move into the reverse and back. There is no look behind and no front-wall logic
([0025](../decisions/0025-back-out-of-a-dead-end.md)).

## Invariants

- `wallsReady` rises once per cell; begin and continue clear the cell's votes, walls and `blocked`.
- With no wall in view the move holds the gyro heading. The `WallSteer` keeps its bias across
  `stepCellBegin()` and drops it when the heading moves 20 degrees; a caller that snaps the
  heading to the grid calls `wallSteerReset()`.
- `frontStopMm == 0` turns off all of the front logic.
- The stop is never closer than the braking distance.

## Status

The reverse has host tests of its length, its centring with one wall, two or none, and a heading
error learned over three tiles. It has run on the robot while exploring, over one tile and over two;
a longer one and wheel slip are untried there
([0025](../decisions/0025-back-out-of-a-dead-end.md)).

Host tests, 100% line coverage; `spec/tuning/WallFollow.h` asserts the sampling lead covers the braking
distance.

The host robot model (the real perception, step and motion chain, in random 6x6 mazes under a
left-hand rule, 800 stops over 10 mazes) completes with no position error, no wall contact and the
heading within 4 degrees, also with battery sag, a rough floor, gyro scale 1% and drift 3 deg/min,
a track 3% off, a weak wheel, 15% dropouts and 5% stray side echoes.

Tile boundaries: host tests of an edge moving the centre, one ignored outside the gate, a size learned
over three 270 mm tiles and the count kept, and the feature off. In the host world's hand-built mazes
(254-267 mm tiles) stops are within 3.5 mm along the corridor and 2.6 mm across (sd). On the robot,
the first Section B run (2026-11-27, before this) stopped 99 mm short after five tiles with no wall
ahead; the edges in that log put the boundaries 249-271 mm apart. With boundaries (2026-11-30), two
Section B runs on the robot: four tiles straight to the finish, stopped 5-9 mm from its centre; and
22 moves with 15 turns, 19 boundaries taken, the size learned as 257 mm, every stop with a wall ahead
118-135 mm from it (126 is the centre). `SIDE_EDGE_BEAM_DEG` is measured (0); `US_SIDE_FORWARD_MM` is
the CAD's.

Run on the robot through the mission (2026-10-14), before #30's wall integral and everything
since: steps through cells, stops at dead ends and reads the walls correctly, within the 8 mm step
tolerance. The echo gate, safety stop, blind start and heading fix have only run on the host, and
`FRONT_AGREE_MM`, `FRONT_BLIND_MS`, `WALL_SNAP_MM` and `WALL_SNAP_GAIN` come from the measured
jitter and the host model, not from logs of stray echoes or a long run.

## Known-open way

`openAhead` (set by the caller after `stepCellBegin`, or at `stepCellContinue`) says a side sensor has
measured the way ahead open: a silent front is then an exit with nothing beyond, not a wall in the
dead zone, and the move does not wait `blindMs` for an echo (which would end blocked).
