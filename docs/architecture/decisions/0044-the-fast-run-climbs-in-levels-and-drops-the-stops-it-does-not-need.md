# 0044: The fast run climbs in levels and drops the stops it does not need

- **Status:** Proposed
- **Date:** 2026-12-09

## Context

[0039](0039-corners-as-arcs-in-the-fast-run.md) took the fast run's corners as arcs and left their speed
and the straights' as numbers to raise on the robot. Four things cost it time that nothing needs.

- **The arcs are slow for what the wheels can do.** An arc at 225 mm/s on a 130 mm radius puts the outer
  wheel at 372 mm/s and 0.4 m/s^2 across the robot; at 175 mm/s (the run that was clean) 289 mm/s. The
  motors' feedforward (`KEPT_FAST_FF_*`, measured on the robot) puts 650 mm/s on the right wheel with a fifth
  of the duty to spare. In a kinematic estimate of Section B (random 9 x 9 mazes, ideal wheels, no sensing
  delay) a corner at 175 mm/s costs 0.57 s over the straight, at 225 0.44 s, at 300 0.15 s, at 350 0.03 s;
  a leg between corners gains about 0.1 to 0.7 s from 450 to 600 mm/s, and almost nothing from the
  acceleration alone. The estimate is not a measurement of this robot.
- **The speeds were separate numbers**, five of them, tied by a rule (the braking distance within the wall
  lead) that a change to one could break without the build saying so.
- **The robot stands to read walls it does not use.** On a frozen map (the fast run) the standing reads
  record nothing, and the route over checked edges needs none: 250 ms at the start, and after every pivot.
- **The last corner into Section B's finish is a stop and a pivot** (about 1.4 s against an arc's 0.4),
  because 0039 takes every corner into the target from rest so that the side walls can centre the robot
  before it stops. Only the way out of Section A's marker tile needs that; the finish needs no centring.
- **The way off Section A's marker tile is crawled at 130 mm/s** over the strip and the gap, although the
  line ran at 217-221 mm/s from the same setting on the arena.

## Decision

- **Levels.** `KEPT_FAST_LEVELS` (`spec/tuning/KeptRun.h`) lists the speeds of the straights, their
  acceleration, the arcs, and the pivots and their ramp, one row to a level. `KEPT_FAST_LEVEL` picks one.
  Level 0 is what ran clean on the robot (2026-12-08); each level above it is one step higher; the default
  is 2 (arcs at 300 mm/s, straights at 500 mm/s and 1200 mm/s^2). Whoever tests on the robot raises or
  lowers one number.
- **The wheels set the limit, not a guess.** `KEPT_FAST_WHEEL_MAX_MM_S` is the feedforward run backwards at
  80% of the duty (651 mm/s with the measured fit). The straights' speed and the outer wheel of an arc
  (`speed x (1 + half the track / radius)`) must stay within it, and the stopping distance within the wall
  lead, or the build fails with a message that says which.
- **A frozen drive does not stand to read.** The explorer's `Sense` ends on its first tick when the map is
  frozen. The standing reads stay for a stop that no wall explains and for the start check, which no frozen
  drive asks for.
- **The corner before the target can be an arc** (`CellExplorerT::arcIntoTarget`, set by the fast run for
  Section B's finish: `MissionParams::arcIntoFinish`, `KEPT_FAST_ARC_INTO_FINISH`). The arc ends half a tile
  from the finish's centre and the leg in is the one every arc is followed by. Section A's marker tile keeps
  its last corner from rest.
- **The fast run leaves the marker tile at `KEPT_FAST_APPROACH_SPEED_MM_S`** (220 mm/s). The line follower
  takes over from the speed the robot has.

## Consequences

- Nothing here has run on the robot. The estimate above puts level 2 about 3.7 s under level 1 and level 3
  about 7 s under it in Section B, the arc into the finish about 1 s, the standing reads about 0.25 s each
  and the approach under 1 s; all of it to be shown on the robot.
- A level that fails is found by lowering `KEPT_FAST_LEVEL`; nothing else in the code changes with it.
  What to log at each: the outer wheel's duty against the gyro's yaw rate in an arc, how far off the
  tile's centre the arc ends, and the time of each part.
- Level 3's braking distance is 106 mm in a wall lead capped at 110 mm: the walls ahead are read as late
  as the cap allows.
- The arc into the finish ends the run on the finish tile a little off its middle. If the finish must be
  stopped on to within a few millimetres, `KEPT_FAST_ARC_INTO_FINISH` goes back to false.
- Route choice is not changed. The route planner costs corners as stops and pivots; for the arcs the real
  cost is lower. In the same estimate that costs 0.05 to 0.17 s a run on average, up to 3.4 s on one maze in
  twenty, so it stays as it is.

## Alternatives considered

- **A faster gyro filter** to cut the lag in the heading loop: [0008](0008-mpu6050-heading-and-tilt.md)
  keeps it at 20 Hz so that motor vibration cannot alias into the 100 Hz samples; the lag at a corner's
  yaw rate is about a degree. Not changed.
- **Yaw rate ramped into and out of an arc**, as the micromouse book's transition segments: a change to the
  arc's path that has to be measured, since the exit point is what ends an arc on the tile. Left for the
  robot.
- **A faster approach to marker B and a faster line acceleration**: the entry stops on a pattern within
  34 mm and the line's gains were tuned at 500 mm/s^2 ([0041](0041-run-the-line-at-450-mm-s-with-the-speed-held.md),
  [0042](0042-end-the-line-and-the-entry-by-the-side-walls.md)); not touched without the robot.
- **A separate cost model for the fast run's route**: see the last consequence.
- **Diagonal runs**: the gap between two wall ends on a diagonal is about `TILE_PITCH_MM / sqrt(2) - 9` =
  175 mm, narrower than the robot (186 mm).
