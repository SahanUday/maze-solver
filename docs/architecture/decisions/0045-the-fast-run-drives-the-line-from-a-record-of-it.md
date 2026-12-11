# 0045: The fast run drives the line from a record of it

- **Status:** Proposed
- **Date:** 2026-12-09

## Context

With Section A and Section B taken at level 6 ([0044](0044-the-fast-run-climbs-in-levels-and-drops-the-stops-it-does-not-need.md)),
the line was the fast run's slowest part: 7.5 s of a 21.9 s run (2026-12-09). The trace showed the
robot all but stopping in the same four places every run, and its speed going up to 700 mm/s between.

- **The follower meets every bend unprepared.** It steers on the array's error alone, so it turns once
  the line has run off; the error then cuts its speed (`LINE_SLOWDOWN_*`) and, at the right-angle
  corner, the array loses the line and the robot searches in place at 60 deg/s.
- **The line's speed was not the robot's.** The line ran on the explore's feedforward, about 40 % over
  the measured wheels: a reference of 450 drove the robot at 650 to 700, so a braking plan in
  references came late.
- **The course is known.** The explore and the safe run drive the same line before the fast run does.

## Decision

- **Record the line.** The explore and the safe run record the heading every 60 mm of the line part
  (`motion/LineProfile.h`) and save it beside the maps (EEPROM block 6, [storage](../modules/storage.md));
  the fast run reads it with them. Without a record the fast run drives the line as before.
- **The line on the measured wheels** in the fast run (`KEPT_FAST_LINE_MEASURED_FF`): its speeds are the
  robot's.
- **Speed by sharpness.** Each 60 mm step is held to a 170 deg/s turn, no lower than 260 mm/s, braked
  for at 800 mm/s^2 from 60 mm early; 650 between bends; picking up at 1500 after them.
- **Turn in early.** The record's turn over the next 60 mm (at most 30 degrees) is added to the
  follower's heading reference. Where that turn is 25 degrees or more, the robot is given its turn rate
  and the inner wheel may slow as far as it needs; the error slowdown is off there. The fast run searches
  at 180 deg/s.
- **A sharp corner is one planned arc** (45 degrees or more within two steps: on the team's line, the
  right-angle one). Down to 300 mm/s by 80 mm before it, the follower runs until the array tells the
  corner (the line 18 mm off to its side, or gone), then the robot drives an 86 mm arc, the array's
  distance ahead of the axle, through the record's turn, and the follower takes over.
- **Roll on into Section B.** Where the kept route goes straight on from the entry tile, the fast run
  rolls over marker B's middle into Section B's first step instead of stopping on it
  ([bridge_entry](../modules/bridge_entry.md)).

## Consequences

- The line went from 7.5 s to 6.1-6.2 s, the entry onto Section B from 1.1 s to 0.5 s; the full course
  from 21.9 s to 19.7 s, in a three-trial rehearsal too (explore, safe, fast on a fresh map).
- The fast run depends on a record of this line: a line changed after the safe run is driven with the
  wrong bends until the next safe or explore run records it. The array still steers; the record only
  sets speeds, leads the turn and starts the corner's arc, which the array triggers.
- Distances along the record count from where the line was first seen, so the odometer's drift over
  Section A does not move the bends; over the line itself the fast run and the record agreed within about
  60 mm, which the windows (60 mm early, 200 mm before a planned corner) cover.
- The record is the heading the explore's robot drove, not the line itself: it lags the real corner and
  smooths it. The planned corner's turn comes from it (84-86 against a right angle); the follower corrects
  the rest.

## Alternatives considered

- **One speed for every bend** (300 mm/s): the line got slower (8.5 s); the gentle S-bend did not need
  it, and on the explore's feedforward the robot still came into the sharp bends too fast.
- **A lower speed only**: the near-stops came at every speed tried; it is the follower turning late, not
  the speed, that loses the line.
- **The corner on the record's distance alone**: the record and the run differ by tens of mm there;
  the array tells the corner to the millimetre.
- **A stop and pivot at the corner**: slower than the arc (about 0.8 s at the maze's pivot rate).
