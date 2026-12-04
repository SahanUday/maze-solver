# 0037: End the line where the board meets Section B's floor, and drive onto the entry tile

- **Status:** Accepted
- **Date:** 2026-12-04

## Context

The line follower could end a line only on white floor (`LINE_END_LOST_MM`, set to 0), and it took an
all-black view for "the array is lifted at a crest, carry on". A run from START therefore stayed in
`Line` for ever, and `BEntry` began Section B's map wherever it was placed, without moving (#60).

What the bridge-in looks like, from the team's photos of their arena (2026-12-04), not from the
earlier issue text, which assumed a crest part-way along the bridge:

- Section A sits higher than the floor: the board starts at marker A's tile edge, with no gap, and runs
  down a ramp. The line zone is a flat white board with a straight, two sharp right-angle corners and
  an S-bend. It ends up a ramp whose top meets Section B's entry tile, and the line runs to that edge.
- The entry tile is black floor, then marker B, the same design as marker A: a white frame around a
  black box on the tile's centre, about 35 mm of black floor between the board's end and the frame.
- The array is 86 mm ahead of the axle: when it reaches the floor, the wheels are still on the ramp
  and the robot is nose-up. A rule asking for level ground cannot see the end.
- The rules' marker (a 90 mm white square, 30 mm black centre) has about 80 mm of black floor before
  its white.

## Decision

**The line ends when black floor (not air) follows the line, then white or more black; a part of its
own drives on to the entry tile's centre, and the map begins there.**

- `lineFollowStep` takes the floor class. After the line has been seen, black for
  `LINE_FLOOR_BLACK_MM` (12 mm) puts the robot off the board; the next all-white view (the marker's
  frame), or the black running on to `LINE_FLOOR_LONG_MM` (60 mm, the rules' marker or none), is
  `OnFloor`. If the line comes back first, the black was a seam or a dip and following carries on.
  Air never counts. The slope is not asked. The run of black is a `FloorRun` (`sense/FloorPattern.h`),
  the counter Section B's finish uses for white, generalised to any class.
- `OnFloor` keeps rolling along the line's last heading; `Line` hands over to `BEntry` without
  stopping.
- `BEntry` (`mission/BridgeEntry.h`) drives straight on along that heading and stops with the axle on
  the tile's centre: `BRIDGE_IN_BOARD_TO_CENTRE_MM` past where the array met the floor, moved onto
  marker B's box centre when the floor pattern tells the marker within `ENTRY_MARKER_TRUST_MM` of that.
  Section B's map begins there, North the robot's heading, the edge behind closed. Placed on the tile
  as a run's first part, `BEntry` drives nothing, as before.

## Consequences

- A run from START can reach Section B's parts. In the host world, from every corner and opening of
  the entry, the robot follows the bends, climbs, ends on the floor and stops 9-11 mm from the
  tile's centre, within about 2 deg of square, then explores, finds the finish and proves the path.
- Every value is a stand-in until measured on the robot: the board's end to the centre (half of
  `TILE_PITCH_MM`), marker B's sizes (marker A's), the two floor lengths, and whether the ramp's top
  reads as air. A dark seam over 12 mm long on the board and followed by white would end the line
  early.
- The heading of Section B's map is the line's last heading: the line must run square into the
  tile. The walls correct a small error once the exploring begins.
- `markerArrayPosMm` became `arrayPosMm` in `sense/Perception.h`, shared by marker A and marker B.

## Alternatives considered

- **End on level black only (the first draft).** Guarded against a crest part-way along the bridge.
  The team's arena has none, and the robot is nose-up at the real end.
- **End only on the marker pattern.** The pattern needs the frame, the box and the far frame: the
  robot would cross most of the tile before knowing it had left the line, and an arena without the
  marker would never end it.
- **Begin the map at the line's end and let the explorer step onto the centre.** The explorer steps
  whole tiles from centres. Starting it 200 mm short would need a half-step mode in the explorer for
  one place on the course.
