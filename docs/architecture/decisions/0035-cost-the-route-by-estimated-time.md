# 0035: Cost the route by estimated time

- **Status:** Accepted
- **Date:** 2026-12-04
- **Supersedes:** in [0034](0034-plan-on-where-the-maze-lies-not-on-a-copy.md), `K` over the whole map; in [0018](0018-route-by-estimated-time-and-prove-it.md), the relevance sets and "about
  three searches per decision", the tie-break rule, "runs on the real 9x9", and the stop at the run
  limit ([0022](0022-no-run-ends-on-time.md) had already removed it). The rest of 0018 stands.

## Context

[0018](0018-route-by-estimated-time-and-prove-it.md) decided that the route is chosen and proved by
estimated time, not by tile count. Since then the proof by tile count was built
([0034](0034-plan-on-where-the-maze-lies-not-on-a-copy.md)), and the start orientation was settled
(#65: the same in all three trials, so the stored map needs no rotation). What a host simulation
shows (scratch, not in the repo; 300 random 9x9 mazes per row, the robot's own acceleration, assumed
turn times of 1.05 to 2.5 s):

- A maze with no loops has one route: every objective agrees.
- With loops (15 to 30 % of walls knocked out), the fewest-tiles route with ties broken at random is
  slower than the fastest in 18 to 40 % of mazes, by 3 to 5 s on average. Fewest tiles, then fewest
  turns, is slower in 4 to 18 %, by 0.7 to 2.6 s on average and 12 s at most.
- A turn costs about as much as a tile, so turns decide the route.
- No constant of the fast level is measured (#54). Only measured constants make the route the fastest
  there.

Also: the proof's soundness (`L <= true cost <= K`) holds for any positive route cost, so the loop of
[0034](0034-plan-on-where-the-maze-lies-not-on-a-copy.md) stays and only the cost changes. The explored
tiles are what 0018's relevance sets were for, and `K == L` already ends the proof without them.

## Decision

**The one objective is the estimated time of the run, in 10 ms ticks.** It is what the rules rank and
0018 decided; the tile count and fewest-turns objectives are not kept in the firmware, only as models
in the tests. The route can have more tiles than the fewest when that is faster. The constants
(`spec/tuning/RoutePlan.h`: speed, acceleration, turn times; `<<TBD CALIBRATION>>`) are stand-ins until
the robot tests (#54) measure them; the proof is sound for any positive costs, only the route's speed
on the robot depends on them.

**One search.** `lib/maze/Cost.h` builds a `CostModel` from them: ticks of a straight of k tiles, and of
a quarter and a half turn. A straight of k tiles is `d/v + v/a` from rest to rest when long enough to
reach `v`, else `2 sqrt(d/a)`, built at compile time. The search (`Proof.h`) works on (tile, heading)
states inside one window, with edges that are a turn in place or a straight of up to 15 tiles, and keeps
a queue of the tiles whose cost changed; it needs no heap. The start heading is the map's North (#65),
the arrival heading is free. The proof otherwise is unchanged:

- `K`, the closed search, runs inside the box of what the checked edges reach, which lies inside the
  maze. A box wider than the maze (a stray "open" through an outer wall) is not trusted: `K` is then the
  cheapest closed route inside an allowed placement, the edges past the maze are ignored, and a goal the
  checked edges reach but no placement holds is `NoPlacement`.
- `L`, the open search, runs once per allowed placement, and drops any label that is not below the best
  so far.
- `Proof` has the `cost` in the model's units and the `steps` in tiles. The stored `proved` stays the
  steps (no change to the store, [0030](0030-one-eeprom-layout-for-the-calibration-and-the-maps.md)); the
  predicted time is recomputed from the map when it is read.

**Ties.** 0018's tie-break (fewer turns, then fewer unverified edges) is not coded: the cost already
counts a turn, and equal costs may take either route. Which equal route is named changes which edge is
looked at first: over 48 Section B runs on the host the proofs and their lengths are the same and the
looks 386 against 395.

## Consequences

- With a unit model (every tile costs 1) the status and cost are those of the tile-count proof on every
  map of a host run over random 4x4 and 9x9 maps; only the choice among routes of equal length differs.
  A closed route that leaves every placement is `NoPlacement` only when none lies in one.
- `+1.2 KB` of RAM (the search's costs and parents: 972 B for the 9x9, 192 B for the 4x4); static RAM
  is 5,045 B of 8,192 B, 61 %, over the soft 60 % threshold of the RAM check.
- Host cost, as the number of label updates in one call: 4,500 to 6,200 on average and 11,000 at most
  on half-explored 9x9 maps (about two searches); 69,000 on an empty map (31 searches, the worst case).
  Not timed on the AVR: a call may take more than one 10 ms tick (#54).
- The route can have more tiles than the fewest, so the mission tests compare the proved length with the
  tiles of a cheapest route (an exhaustive search by the same model, in `MazeGen.h`). Two runs in the
  simulated arena jam (a pivot or a step) on the routes time picks and finish on those the tile count
  picks; each is exempted by name in its test (`test_section_b`). Over 120 hand-built layouts and 200
  entries the jams that tile count has stay the same and the proofs are the cheapest routes (one run
  with a misread map aside, which the old proof ended unproved by luck). Whether such a jam is the simulator's
  or the robot's is not known.
- Nothing here has run on the robot, and the constants are stand-ins.

## Alternatives considered

- **Relevance sets (0018).** Visit any unseen tile whose best route through it beats `K`. More code and
  three searches per decision for a choice of look the existing loop already makes soundly.
- **Keep the tile count and tiles-then-turns as spec choices.** Neither is what the competition runs;
  the tests keep them as models to check the search against.
- **A separate planner for time.** Two searches to keep equal.
- **The whole map as one window.** 1,156 states for the 9x9 map's 17x17 cells: 2.3 KB of costs alone.
- **Compute the model at boot with `sqrtf`.** Tables in RAM and float in the planner's path; the
  compile-time table is 38 B (in RAM as well as flash on the AVR) and the search stays integer.
