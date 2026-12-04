# 0036: Check the start tile against a kept map, in the explorer

- **Status:** Accepted
- **Date:** 2026-12-04

## Context

Trials 2 and 3 are to drive a map kept from trial 1 ([0017](0017-explore-then-prove-then-run-the-proven-path.md),
[0030](0030-one-eeprom-layout-for-the-calibration-and-the-maps.md)). Each map is start-relative: its
centre is the start tile and North is the heading at the start ([0009](0009-explore-in-a-start-relative-map.md)),
and it is read back with the robot on that centre facing North. What holds:

- The university confirmed one start orientation, announced on the day, the same start tile and the
  same direction for all three trials (#73, decision 10). The kept map's North is still right: nothing
  is to be turned.
- The robot can still be put down wrong: another tile, turned by hand, or a map from another maze.
  Driving a wrong map from there means walls where the map has none.
- The race clock starts when the robot leaves START (rules p.5). Standing on the start tile costs no
  attempt.
- Section A and Section B start the same way; only the map's size differs. The explorer
  (`CellExplorerT<N>`) is the one both drive with, and its drive-to-tile mode begins by standing and
  voting on the three walls anyway.
- On the robot (bench firmware, 2026-12-04), a side wall beside a robot standing still read 128 and
  132 mm in turn, one value for up to 460 ms, and the side sensor's frozen rule (400 ms unchanged)
  dropped real walls while it stood. The front's rule was already by travel.

## Decision

**The explorer checks, before its first move, that the robot stands where a kept map has it, and
stops where it is if not.**

- `maze::explorerAgrees(map, front, left, right)` compares the walls heard standing with the map at
  its pose: `Agrees`, `Disagrees` (an edge both heard and looked at on the map is otherwise, either
  way) or `NothingCompared`. A silent sensor and an edge the map never looked at say nothing.
- `cellExplorerDriveTo(ce, target, checkHere)`: with `checkHere` the first reading of the drive is
  compared before anything is recorded. Anything but `Agrees` ends the drive in `MapMismatch`, the
  robot unmoved. Nothing compared does not agree: a check that compared nothing has not shown anything.
- The map is never turned, and no rotation switch is built.
- A side sensor is frozen only when its reading does not change over `SIDE_FROZEN_MM` (60 mm) of
  travel, as the front is judged: at rest, and turning in place, nothing freezes. 60 mm is the old
  400 ms at the exploring speed.

## Consequences

- The run that drives a kept map (the speed run, #66) passes `checkHere`, for either section's map.
  Nothing in the mission does yet.
- A robot put down wrong stops before it moves: the operator puts it right and starts again, or
  switches to exploring.
- Each explorer grows by one flag.
- Only three walls are compared: a tile with the same heard walls, facing the same way, passes. The
  edge behind is not heard.
- Exploring is unchanged except that a still robot keeps its side readings: the first reading of a
  run, after the countdown, now records the start tile's side walls.
- Checked on the robot with the bench's `ck` (keep the walls here as a map's start tile) and `cc`
  (run the check against it): the kept tile untouched and picked up and put back agreed; another
  tile, and the robot turned 90 degrees either way and 180 degrees on the kept tile, disagreed; every
  side reading was kept while standing.

## Alternatives considered

- **Explore instead, on a mismatch (#65's draft).** Leaving START starts the clock, and a run driving
  a kept map is not one that saves a map: the trial would be spent exploring with nothing kept.
  Standing still costs nothing.
- **A check of its own in each section's part, with its own votes.** The explorer stands and votes on
  the same three walls at the start of the drive anyway; a second reading duplicates it, once per
  section.
- **Find the robot on the map (grid or Markov localization).** For a robot that does not know where
  it is. Here the start tile and heading are fixed; only an operator's mistake or another maze's map
  is to be caught.
- **Turn the map to the heading the robot faces.** Nothing in the rules needs it (decision 10).
- **Keep the side frozen rule by time, and make the check read longer.** Standing longer only freezes
  more: a still robot's side reading does not change at all.
