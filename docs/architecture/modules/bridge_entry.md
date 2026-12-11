# bridge_entry

From the line's end onto Section B's entry tile: drive on square to the maze, centring on the side walls,
and stop on marker B's centre, or where the side walls put it
([0042](../decisions/0042-end-the-line-and-the-entry-by-the-side-walls.md)). Pure logic in `include/mission/BridgeEntry.h`, checked on the
robot, with no host test. The mission manager runs it as the part `BEntry` when `Line` hands
over ([mission_manager](mission_manager.md), [0037](../decisions/0037-end-the-line-on-section-b-floor.md)).

## Interface

- `BridgeEntryParams` - `speedMmS`, `markerWithinMm`, `frontStopMm`, `wallKp`, `steerMaxDeg`,
  `wallsToCentreMm` (0 = the marker alone), `wallsLagS` and `wallsArmMm`. Values: the `ENTRY_*` constants in
  `spec/tuning/LineFollow.h`.
  The marker has no parameters of its own: it is marker A's design and is told with
  `MissionParams::pattern`.
- `bridgeEntryWatch(be, pattern, perception)` - one tick of the watch for the marker; true once told.
  The manager runs it through `Line` (not while the follower pivots in a search) and `bridgeEntryStep`
  runs it after.
- `bridgeEntryWalls(be, params, perception)` - one tick of the watch for both side walls; true once they
  have lasted 60 mm. The manager runs it through `Line` and ends the line on it when no line is in view.
- `bridgeEntrySquare(lineDeg, mazeDeg)` - the maze direction nearest the line's last heading.
- `bridgeEntryBegin(be, params, fb, floorFromMm, headingDeg)` - `floorFromMm` is the axle's odometer
  when the array met the floor (`LineFollow::floorFromMm`), `headingDeg` the heading to drive in on. It
  keeps what the watches have seen.
- `bridgeEntryStep(be, params, pattern, wall, plan, perception, dtMs, target)` - `Running`, `Done` (stopped on the
  marker's centre, or where the walls put it), `RolledIn` (`rollThrough`: the axle has passed the
  marker's centre, moving), `NoMarker` (the manager's fault of that name) or `Stuck` (no progress, the
  manager's `StuckStep`). `markerSeen` and `markerCentreMm` say whether and where the marker was told.

## How it works

A `Straight` (`motion/MotionPrimitives.h`) drives on along the squared heading (35 degrees or more from
every maze direction: the line's own). The floor pattern
that tells marker A (`floorPatternStep`) reads the array's path (`arrayPosMm`), air taken for black
(`airAsBlack`: Section B's floor reads as high as air). It is watched from the line on, so a frame
crossed before the hand-over is not lost: where the board ends close to the frame, the end is told
only in the box. The marker is told once the far frame is under the array, with the axle about 15 mm
short of the box's middle; the straight's end is moved onto that middle (`straightRetarget`, never
nearer than braking allows, at the plan's braking rate), and the robot stops there. No distance from
the board's end to the centre is assumed.

**Rolling in.** The fast run, where its kept route goes straight on from the entry tile
(`keptFirstStepAhead`), sets `rollThrough`: once the marker is told, the straight is not stopped, and
the entry ends as the axle passes the box's middle. The manager begins Section B's map there and hands
over in the same tick (`HandOver`); its first step starts from the speed the robot has. Stopping, the
robot had run past the middle and backed up, 1.1 s on the tile; rolling, 0.5 s (2026-12-09,
[0045](../decisions/0045-the-fast-run-drives-the-line-from-a-record-of-it.md)). Rolling in, the marker
alone gives the centre: the side walls' stop is not used.

**Walls.** With no marker told, the straight's end is moved to `ENTRY_WALLS_TO_CENTRE_MM` past where both
side walls were first heard, less `ENTRY_WALLS_LAG_S` of travel at the speed then; a marker told later
takes over. Walls are not looked for in the first `ENTRY_WALLS_ARM_MM` of the line.

**Centring.** The line may lead in off the tile's middle. From the first white under the array after
the line's end, or once the walls are sure (marker B's frame, where the tile's side walls are beside the robot) the held heading is
turned toward the middle: `ENTRY_WALL_KP` degrees per mm of `wallCenterError` ([wall_sense](wall_sense.md)),
at most `ENTRY_STEER_MAX_DEG`, from both side walls or from the one there is. Section B's map takes
the squared heading as North, not the angle the robot stops at.

Until the marker is told, a wall ahead brings the straight's end nearer, never farther: to where the
front reads `ENTRY_FRONT_STOP_MM`, 20 mm past a tile's centre.

The straight's first end is a give-up line: the array `markerWithinMm` past the board's end. The
marker lies on the tile the board ends on, so it is told well before; a drive that reaches the line
without marker or side walls, or stops at a wall ahead without them, ends in `NoMarker`, and Section B's map is not begun from a guessed centre.

## Status

On the robot (2026-12-04) the line ended on the entry tile (after `airAsBlack`) and two runs from the
bottom of Section A's ramp stopped on marker B; on the team's tile its centre is about 195 mm past the
board's end. The watch from the line on and the stop short of a wall have not run on the robot.
On the robot (2026-12-08, without centring) the line led in about 25 mm left, and two safe runs caught
the left wall and ended in `NoMarker`.
Later on 2026-12-08, with a flat 155 mm wall stop and the line at 450 mm/s, four runs of four ended in
Section B with the side readings 123-142 mm (about 126 is centred). The speed-corrected wall stop has not run
on the robot, nor has the squaring after a whole Section A.
