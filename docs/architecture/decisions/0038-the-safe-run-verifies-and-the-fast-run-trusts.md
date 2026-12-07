# 0038: The safe run verifies and corrects the kept map; the fast run trusts it

- **Status:** Accepted
- **Date:** 2026-12-07

## Context

[0017](0017-trial-roles-and-the-stored-path.md) gives the three trials their jobs: trial 1 explores and
proves, trial 2 runs the best known route with safe settings, trial 3 runs the same route with the
maximum settings. It does not say what the two later runs do about the map they drive. The best time of
the three counts.

What the robot showed (2026-12-07):

- A run on the kept map needs no exploring: the route to the finish is known over checked edges, and
  the explorer's drive-to mode (`cellExplorerDriveTo`) already follows one.
- The explorer writes the walls it reads into the map as it goes. At the speeds of a fast run the
  readings are worse: in the host model the kept map was changed by the wall readings alone (an
  edge it had open read as a wall) at 350 mm/s and above, which closed the route and ended the run in
  `TargetUnreachable` in 21 of 21 mazes. Below 300 mm/s it was changed in 1 of 21.
- A kept map can still be wrong (a wall the exploring never heard). Driven as it is, the robot runs
  into it. The safe run, which reads the walls and writes the one it hit, found such a wall on the
  robot and the route went round it.
- Time is spent on stops and turns, not on top speed: in a safe run's Section B, steps took 45.7 s,
  turns 25.2 s and the standing reads 5.0 s. In the host model the whole route took 62 s at 300 mm/s
  and 59 s at 400.

## Decision

**Trial 2 is the verifying run, trial 3 the fast run, and only trial 1 explores.**

- Both start from the start tile with the maps trial 1 kept, take Section A's way out and Section B's
  finish from them (`mission/KeptRun.h`), and drive: Section A to the marker's tile and out over the
  strip and the gap (`AExit`), the line, the entry, and Section B to the finish tile (`BExplore` as a
  drive to a tile), ending on it. They do not explore, prove or re-read the way out.
- **The safe run** (DIP2 off) reads the walls as it drives. The walls it reads on the start tile and
  the entry tile must agree with the kept map, or the run ends in `MapMismatch` before it moves on
  (0036). A wall it finds where the map has none is written, which changes the route. When the run has
  ended on the finish with such corrections, the corrected maps are saved (`RunSave`, `writeBack`) with
  the proved length cleared, so the fast run drives a map that has been driven.
- **The fast run** (DIP2 on) does not write the walls it reads (`CellExplorer::mapFrozen`) and does
  not check the start tile. It keeps the controls that are not about the map: wall centring and the
  braking at a stop.
- The two differ in speed (`spec/tuning/KeptRun.h`) and in wall centring gain, which both raise from
  the explore's (`KEPT_WALL_KP`). Only trial 1 overwrites the stored maps otherwise.
- A speed run with no kept maps, no line calibration or an unreadable store is refused at the panel
  (the error LED blinks fast), as an unbuilt mode is.

## Consequences

- Trial 3 is only as good as the map. A wall that neither trial 1 nor trial 2 found ends it (a fault
  at best). That is the cost of not checking, which the owner of the robot accepted.
- If trial 2 fails, trial 3 still has the map as trial 1 left it, plus any correction trial 2 saved
  on a run that reached the finish. Corrections only add walls, which can only lengthen the route.
- A route the safe run corrected is no longer the one trial 1 proved: `proved` is saved as 0.
- Sections A and B are driven as one run from the start tile, so Section A's kept map and Section B's
  must be of one course (`RunSave` already makes map B unreadable when map A is saved, 0033).
- The speeds are not final. On the robot the safe run at 250 mm/s completed the course three times
  (115, 112 s; trial 1 took about 6 minutes). The fast run at 300 mm/s and 700 mm/s^2 failed in
  Section B: after a turn the right tyre rubbed the wall and the step ended in `StuckStep`. The wall
  centring was then about 25-30 mm off the centre for several tiles after the entry; the larger gain
  above is from the host model and is checked on the robot only in the safe run so far. The fast run's
  speed is set equal to the safe run's until it has run.

## Alternatives considered

- **Both later runs verify.** A fast run that rewrites the map at 350 mm/s breaks its own route, and the
  checking costs time in the run that counts.
- **No verification run: trial 2 and 3 both fast.** A wrong map costs a whole trial, and the best time
  of three would be spent on finding it.
- **A dedicated path follower that does not use the explorer.** More code for the same drive; the
  explorer's drive-to mode is tested and carries the stop, turn and wall logic. A follower that rolls
  through corners without stopping is where the time is, and is later work on top of this one.
