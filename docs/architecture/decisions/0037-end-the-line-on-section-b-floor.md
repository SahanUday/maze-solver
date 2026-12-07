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
  black box on the tile's centre. The black floor between the board's end and the frame looked about
  35 mm long in the photos; the robot runs below put it near 100 mm.
- The array is 86 mm ahead of the axle: when it reaches the floor, the wheels are still on the ramp
  and the robot is nose-up. A rule asking for level ground cannot see the end.
- The rules' marker (a 90 mm white square, 30 mm black centre) has about 80 mm of black floor before
  its white.
- On the robot (2026-12-04, the first run from the bottom of Section A's ramp), Section B's entry
  floor read 1008-1015 and then 1020-1023 on every channel, which the air rule (7 channels at 1018
  or more) calls air; Section A's floor reads 1009-1020. A first version that let air break the
  black took marker B's frame for a lost line, pivoted and hit the tile's wall.
- On the next runs a version that stopped `BRIDGE_IN_BOARD_TO_CENTRE_MM` (half a tile) past the
  board's end stopped 35-65 mm short of marker B's centre: on the team's tile the centre lies about
  195 mm past the board's end. Where the board meets the tile is the arena builder's choice; the
  rules fix only the marker.

## Decision

**The line ends when black floor follows the line, then white or more black; a part of its
own drives on and stops on marker B, read as marker A is, and the map begins there.**

- `lineFollowStep` takes the floor class. After the line has been seen, black for
  `LINE_FLOOR_BLACK_MM` (12 mm) puts the robot off the board; the next all-white view (the marker's
  frame), or the black running on to `LINE_FLOOR_LONG_MM` (60 mm, the rules' marker or none), is
  `OnFloor`. If the line comes back first, the black was a seam or a dip and following carries on.
  Air counts as black (`airAsBlack`, `sense/FloorPattern.h`): no gap or crest lies where the line
  ends, and Section B's floor reads as high as air. The slope is not asked. The run of black is a
  `FloorRun` (`sense/FloorPattern.h`), the counter Section B's finish uses for white, generalised
  to any class.
- `OnFloor` keeps rolling along the line's last heading; `Line` hands over to `BEntry` without
  stopping.
- `BEntry` (`mission/BridgeEntry.h`) drives straight on along that heading and stops with the axle on
  marker B's box centre. Marker B is marker A's design, so it has one set of sizes and windows and the
  same detector (`floorPatternStep`, `MissionParams::pattern`; air read as black, as above), watched
  from `Line` on: a frame crossed before the hand-over still counts. No distance from the board's end
  to the centre is assumed. Until the marker is told, a wall ahead ends the drive short of it. If the
  marker is not told by then, or before `ENTRY_MARKER_WITHIN_MM` (a tile and a half) of floor has
  passed under the array, the run ends in the fault `NoMarker`.
  Section B's map begins there, North the robot's heading, the edge behind closed. Placed on the tile
  as a run's first part, `BEntry` drives nothing, as before.

## Consequences

- A run from START can reach Section B's parts. In the host world, from every corner and opening of
  the entry, and with the board's end 100, 110, 125 or 195 mm from the tile's centre, the robot follows
  the bends, climbs, ends on the floor and stops 6-8 mm from the centre, within 1 deg of square,
  then explores, finds the finish and proves the path.
- The floor lengths are stand-ins until measured on the robot. A dark stretch on the board over 12 mm
  long and followed by white, or over 60 mm long (an array lifted at a crest), would end the line
  early.
- The end needs the robot near square to the tile. In the host world, with the line meeting the tile
  12 deg off, most runs miss the floor or the marker, and some stay in `Line` against a wall.
- A missed marker ends the run where it could have gone on from a guessed centre: a map begun off
  the centre puts every step after it off as well.
- The heading of Section B's map is the line's last heading: the line must run square into the
  tile. The walls correct a small error once the exploring begins.
- `markerArrayPosMm` became `arrayPosMm` in `sense/Perception.h`, shared by marker A and marker B.

## Alternatives considered

- **Stop a measured distance past the board's end, moved onto the marker if it is near (the second
  version, run on the robot).** The distance belongs to one arena, not the rules, and was 65 mm out
  on the team's: the marker, 62 mm from the estimate, was refused, and the robot stopped short. The
  marker's box also had to be aimed at from where it began, a second reading of the pattern.

- **Let air break the black (the first robot run).** Section B's floor reads as air: the line was
  never seen to end, and the frame started a search.
- **Raise the air threshold.** Real air reads 1021-1023 and Section B's floor up to 1023: no
  threshold tells them apart.
- **End on level black only (the first draft).** Guarded against a crest part-way along the bridge.
  The team's arena has none, and the robot is nose-up at the real end.
- **End only on the marker pattern.** The pattern needs the frame, the box and the far frame: the
  robot would cross most of the tile before knowing it had left the line, and an arena without the
  marker would never end it.
- **Begin the map at the line's end and let the explorer step onto the centre.** The explorer steps
  whole tiles from centres. Starting it 200 mm short would need a half-step mode in the explorer for
  one place on the course.
