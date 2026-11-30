# 0027: Measure each tile's boundaries from where the side walls end

- **Status:** Accepted
- **Date:** 2026-11-27

## Context

The first Section B run on the team's maze (2026-11-27) ended against a wall after 113 s. After a
turn the robot drove 1240 mm straight, through junctions with no wall ahead, and stopped where the
odometer said the fifth tile's centre was. The wall ahead then read 208 mm instead of the ~126 a
centred robot reads: it was 99 mm short. It turned there, a tyre caught the end of a wall, and the
step stalled.

The cause was the step's model of the maze: every tile 250 mm, and nothing but a wall ahead to
correct the odometer. The team's maze is built by hand. By ruler, its corridors are 245-258 mm
between wall faces and its walls 8-10 mm thick, so tiles are 254-267 mm centre to centre, and no two
alike. Where the side walls ended on that straight, the log puts the boundaries 249, 268, 271 and
271 mm apart. At 250 per tile the error grew by up to 20 mm a tile wherever no wall stood ahead, and
the count of tiles along a long straight would go wrong after about six, corrupting the map.

Every stop that had a wall ahead in that run was within 7 mm of the centre: the front correction
works. The missing piece is along the corridor between such walls.

The host world could not show any of this: its tiles were all 250 mm, its sonars thin rays from the
axle, and the robot an outline-less point that drove through wall corners.

## Decision

**The step measures where each tile begins.** A side wall that ends or begins is a tile boundary,
whatever the tile's size. Each side reading is classed wall (under 200 mm), open (over 290) or
neither (the beam half on a wall's end), and two readings in a row of the new class make an edge,
placed half way between the last reading of the old class and the first of the new
(`sense/WallEdge.h`). The step turns an edge into the boundary as the odometer has the axle on it:
plus the side sensors' lead ahead of the axle (`US_SIDE_FORWARD_MM`, 50 mm from the CAD), minus or
plus the beam's reach on the wall's end (the wall's distance times `tan(SIDE_EDGE_BEAM_DEG)`; 0, as
measured: the sonar loses a wall where it ends), less one sonar refresh of travel for the median
perception passes the sides through. A boundary within
`EDGE_GATE_MM` (70) of where the tile being driven to was expected to begin moves that tile's centre
to half a tile beyond it; farther off it is something else and is ignored. Edges are taken only
before the cell's walls are decided, so they never move a centre the walls were read for. The front
wall, when there is one, still has the last word on the stop.

**The tile size is learned.** The spacing of successive boundaries, divided into whole tiles, moves
the size the step plans with by `PITCH_LEARN_GAIN` (0.3) of the difference, kept within 240-280 mm.
It starts at `TILE_PITCH_MM`, now 260 (the middle of the measured 254-267).

**Tiles are counted by planned centres**, which follow the measured boundaries, not by distance
over a fixed pitch.

**The centre distances follow the measured corridors:** the front stop and single-wall centring aim
at 126 mm from a wall (half of 245-258), and a front reading under 300 mm at the sampling point is
this tile's wall (176-206 mm there; the next tile's is 430+).

**The host world's sonars sit where they are on the robot** (`Ultrasonics::mounted`, now on), so the
tests see edges as the robot does. The hand-built mazes (`Arena::layout`) test the step on tiles of the
measured sizes.

## Consequences

- In the host world, Section B in mazes of 254-267 mm tiles, from every corner, finds the finish and
  proves the true shortest path (24 of 24); Section A finds the marker with the true map. Stops are
  within 4.4 mm along the corridor and 3.1 mm across (sd); before this, 12 of 24 such runs failed. In
  250-272 mm tiles (corridors to 241 mm) the map is never wrong.
- On the robot (2026-11-30), driving past a one-tile gap at 150 mm/s, a side sonar lost the wall and
  found the next one 253 mm apart, the gap itself: `SIDE_EDGE_BEAM_DEG` is 0. `US_SIDE_FORWARD_MM`
  stays the CAD's 50 (the drive put it near 43, ±15 by a photo); the stops below agree with it.
- On the robot (2026-11-30), Section B (`BEntry` to `BProve`) twice from a wall at the corridor's end:
  four tiles straight to the finish, stopped 5-9 mm from its centre (the run that failed on
  2026-11-27 was the same kind of straight); and across the maze, 22 moves, 15 turns and 3 reverses,
  the finish found and a 12-tile path proved. 19 boundaries taken, the tile size learned as 257 mm,
  every stop with a wall ahead within 9 mm of the centre, no turn jammed, no wall touched. Those
  runs also had the turn recovery that follows this change.
- - A pivot swings the rear corners 110 mm from the axle, which leaves 12-19 mm in these corridors: a
  stop a little off the centre can touch. Recovering from that is a change of its own.
- 175 more bytes of RAM (44.8% of the Mega).

## Alternatives considered

- **Keep 250 and rely on the wall ahead.** It is what failed: on long open runs nothing corrects.
- **A per-tile table of sizes.** The maze can be rebuilt; the robot has to measure what is there.
- **Learn the pitch only, no boundary fixes.** The tiles differ by up to 13 mm from each other; an
  average still drifts a tile's worth over a long run.
- **Stop ahead of the centre before a pivot** (the rear corners reach farther than the front). Tried
  in the host world: it leaves the robot off the centre across the next corridor and made contacts
  more frequent.
