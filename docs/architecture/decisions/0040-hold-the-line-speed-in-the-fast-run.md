# 0040: The fast run holds its speed on the line and can slow in a bend

- **Status:** Proposed
- **Date:** 2026-12-07

## Context

On the line the follower's reference position is the odometer, so the distance loop has no error to act on
and the speed is the feedforward's alone (`tuning/LineFollow.h`). On the robot (PR #28, 2026-10-15) a
setting of 130 mm/s gave 120-215 mm/s, and a setting of 170 (177-215 mm/s) lost the line at the first
90-degree bend, where 130 took the bends. The setting is then not a speed: it cannot be raised on purpose, and
a setting that is safe on one floor may not be on another.

In the host world the line is run at about 70 % of the setting (91 mm/s at 130), the other way round from the
robot, so the line's share of a whole-course time in the host (about 88 s of 132 s) is larger than the
robot's will be. The host cannot say where the robot loses the line.

## Decision

- **`LineParams::holdSpeed`**: the follower's reference position advances at the reference speed and the
  distance loop holds it, within `holdLagMm` (30 mm) of the robot so that a robot that cannot keep up is
  not pushed ever harder. It starts again from the robot after a search. Off: the odometer, as before.
- **`LineParams::floorSpeedMmS`**: the speed on the floor after the line (`OnFloor`), which the drive onto
  the entry tile is read at. Always `LINE_SPEED_MM_S`, whatever speed the line is run at.
- **The fast run only** (`keptParamsSet(p, true)`; `KEPT_FAST_LINE_*`): the speed held, the line's speed
  and its slowdown (`slowdownPct`, `slowdownErrMm`: the share of the speed kept at that line error)
  settable. The explore and the safe run are unchanged.
- **The values stay where they were**: 130 mm/s, no slowdown. The change that ships is that the speed is
  held. The first robot run logs the line's speed held; the speed is raised from that, with a slowdown to the
  130 class so that a bend is still taken at the speed that took it.

## Consequences

Host world, 30 courses, whole course (Section A, the line out, the line in, Section B), mean:

| | line open loop | line speed held (130) |
|---|---|---|
| Section A line out | 46.0 s | 33.9 s |
| Section B line and ramp | 41.7 s | 30.1 s |
| whole course | 131.9 s | 108.2 s |

The 24 s are the host plant's shortfall made up (91 mm/s to 130), not a gain to expect on the robot, whose
open-loop speed was at or above 130: **on the robot, holding 130 may make the line slower than it ran**
(the 120-215 mm/s average is not known; 130 held is slower than 150 open loop). That is the price of a speed
that means what it says, and the line is then raised on purpose.

With the speed held at 20 courses in the host: a flat line speed of 300 mm/s ran clean (77.6 s); a flat 350
lost the line in half the runs (10 of 20), and 350 slowing to 130 in a bend ran clean (86.3 s). The slowdown
did what it is for. The host's line is more forgiving than the robot's (the robot lost it at 177-215 mm/s),
so the host's numbers are not the speed to use.

## Alternatives considered

- **Raise the line's setting now**, as the host would allow: the robot lost the line at a setting of 170,
  and a lost line ends the run.
- **A speed term (`KD_DISTANCE`) in place of a moving reference**: it holds a speed but not the position
  the follower's `profileStep` is already ahead of; it would have to be on for every part that uses the
  distance loop.
- **Change the line for every run**: the explore and the safe run have run on the line as it is.
