# 0038: The safe run verifies and corrects the kept map; the fast run trusts it

- **Status:** Accepted
- **Date:** 2026-12-07

## Context

[0017](0017-trial-roles-and-the-stored-path.md) gives the three trials their jobs: trial 1 explores and
proves, trial 2 runs the best known route with safe settings, trial 3 runs the same route with the
maximum settings. It does not say what the two later runs do about the map they drive. The best time of
the three counts.

- A run on the kept map needs no exploring: the way to the finish is known over checked edges, and the
  explorer's drive-to mode already follows one.
- That mode takes the way of fewest tiles. The proof that ends trial 1 is of the cheapest way by
  estimated time ([0035](0035-cost-the-route-by-estimated-time.md)). In the host model, on 469 Section B
  maps, the fewest-tiles way was the costlier one on 89, by 3.4 s on average and 15 s at worst.
- A kept map can be wrong: a wall the exploring never heard. Driven as it is, the robot runs into it.
  On the robot (2026-12-07) the safe run found such a wall, wrote it and went round.
- The explorer writes the walls it reads as it goes, and a reading can be wrong too. A wall written
  where there is none can close every checked way, or even every way.
- The walls ahead are decided a fixed distance before a tile's centre. Lengthened to the braking
  distance of a higher speed, that distance made the host model read walls that are not there: at
  350 mm/s and 700 mm/s^2 the safe run finished 103 of 157 mazes, against 153 with it capped at 55 mm.
- On the robot, time goes on stops and turns, not on top speed: in a safe run's Section B, steps took
  45.7 s, turns 25.2 s and the standing reads 5.0 s.

## Decision

**Trial 2 is the verifying run, trial 3 the fast run, and only trial 1 explores.**

- Both start from the start tile with the maps trial 1 kept, take Section A's way out and Section B's
  finish from them (`mission/KeptRun.h`), and drive: Section A to the marker's tile and out over the
  strip and the gap (`AExit`), the line, the entry, and Section B to the finish tile, ending on it.
  They do not explore or prove first.
- The way is the cheapest by estimated time over the map's checked edges, searched with the proof's
  cost (`explorerPlanRoute`) from where the robot stands, at each stop.
- **The safe run** (DIP2 off) reads the walls as it drives. Those it reads on the start tile and the
  entry tile must agree with the kept map, or the run ends in `MapMismatch` before it moves
  ([0036](0036-check-the-start-tile-against-a-kept-map.md)). A wall it finds where the map has none is
  written, which changes the way. **With no checked way left it looks for one**, at the edges the proof
  names ([prove](../modules/prove.md)); with none to look at even then, it forgets the map's walls once,
  keeping the open edges and the course's own closed edge, and looks again.
- **The fast run** (DIP2 on) does not write the walls it reads and does not check the start tile. It
  keeps the controls that are not about the map: wall centring and the braking at a stop.
- When the safe run has ended on the finish, each map it corrected is saved for the fast run, with its
  proved length cleared, unless the readings have left that map without a way to its goal. Otherwise
  only trial 1 overwrites the stored maps.
- A speed run is refused at the panel (the error LED blinks fast), as an unbuilt mode is, with no kept
  maps, an unreadable store, no line calibration, or a map with no checked way to its goal. For the
  same reason the end of trial 1's proof does not save a Section B map that has lost its way to the
  finish: the copy saved at the finish stays.
- The two runs have their own speed constants (`spec/tuning/KeptRun.h`), equal until the fast run has
  been tried faster, and both use a stronger wall centring gain than the explore (`KEPT_WALL_KP`).

## Consequences

- Trial 3 is only as good as the map. A wall that neither trial 1 nor trial 2 found ends it (a fault
  at best). That is the cost of not checking, which the owner of the robot accepted.
- If trial 2 fails, trial 3 still has the maps as trial 1 left them.
- Map A has one slot: a power cut while a correction of it is being written (about 0.2 s) leaves no
  usable map A, and both later runs are refused.
- A safe run that has to look for a way costs time, and in a run that cannot be finished it can go on
  looking: nothing ends a run on time ([0022](0022-no-run-ends-on-time.md)).
- On the robot the safe run at 250 mm/s completed the course three times (115, 112 s; trial 1 took
  about 6 minutes). Those runs drove the way of fewest tiles; **the time-cost way, the looking for a
  way and the new wall centring gain have not been checked on the robot.**
- The speeds are not final. The fast run at 300 mm/s and 700 mm/s^2 failed on the robot in Section B:
  after a turn the right tyre rubbed the wall and the step ended in `StuckStep`. The wall centring was
  then about 25-30 mm off the centre for several tiles after the entry.

## Alternatives considered

- **Both later runs verify.** A fast run that rewrites the map breaks its own way on a bad reading, and
  the checking costs time in the run that counts.
- **No verification run: trial 2 and 3 both fast.** A wrong map costs a whole trial, and the best time
  of three would be spent on finding it.
- **The way of fewest tiles.** Simpler, and costlier on one map in five of those above.
- **A dedicated path follower that does not use the explorer.** More code for the same drive; the
  explorer's drive-to mode is tested and carries the stop, turn and wall logic. A follower that rolls
  through corners without stopping is where the time is, and is later work on top of this one.
