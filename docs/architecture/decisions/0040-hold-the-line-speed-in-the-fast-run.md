# 0040: The line follower can hold its speed and slow in a bend; the fast run does not hold it yet

- **Status:** Accepted
- **Date:** 2026-12-07

## Context

On the line the follower's reference position is the odometer, so the distance loop has no error to act on
and the speed is the feedforward's alone (`tuning/LineFollow.h`). On the robot (PR #28, 2026-10-15) a
setting of 130 mm/s gave 120-215 mm/s, and a setting of 170 (177-215 mm/s) lost the line at the first
90-degree bend, where 130 took the bends. The setting is then not a speed: it cannot be raised on purpose, and
a setting that is safe on one floor may not be on another.

On the competition arena (2026-12-08, PR #117's robot runs) a setting of 130 mm/s averaged 217-221 mm/s,
and the robot stuck at the bump at the foot of the ramp into Section B at 200 to 275 mm/s.

In the host world the line is run at about 70 % of the setting (91 mm/s at 130), the other way round from the
robot, so the line's share of a whole-course time in the host (about 88 s of 132 s) is larger than the
robot's will be. The host cannot say where the robot loses the line.

## Decision

- **`LineParams::holdSpeed`**: the follower's reference position advances at the reference speed and the
  distance loop holds it, within `holdLagMm` (30 mm) of the robot so that a robot that cannot keep up is
  not pushed ever harder. It starts again from the robot after a search. Off: the odometer, as before.
- **The fast run has its own line values** (`KEPT_FAST_LINE_*`, applied by `keptParamsSet(p, true)`):
  whether the speed is held, the speed and its slowdown (`slowdownPct`, `slowdownErrMm`: the share of the
  speed kept at that line error). The explore and the safe run are unchanged.
- **The hold is off** and the values are the line's own: 130 mm/s, no slowdown. Holding 130 would run the
  line slower than the robot runs it by feedforward alone. It is turned on together with a speed taken from
  a robot log of the line held, with a slowdown for the bends.

## Consequences

Host world, 30 courses, whole course (Section A, the line out, the line in, Section B), mean:

| | line open loop (as set) | line speed held (130) |
|---|---|---|
| Section A line out | 46.0 s | 33.9 s |
| Section B line and ramp | 41.7 s | 30.1 s |
| whole course | 131.8 s | 108.1 s |

The 24 s are the host plant's shortfall made up (91 mm/s to 130), not a gain to expect on the robot, whose
open-loop speed is above 130.

With the speed held at 20 courses in the host: a flat line speed of 300 mm/s ran clean (77.6 s); a flat 350
lost the line in half the runs (10 of 20), and 350 slowing to 130 in a bend ran clean (86.3 s). The slowdown
did what it is for. The host's line is more forgiving than the robot's (the robot lost it at 177-215 mm/s),
so the host's numbers are not the speed to use.

## Alternatives considered

- **Hold 130 in the fast run now**: the setting would mean what it says, at the price of a line slower than
  the robot runs today.
- **Raise the line's setting now**, as the host would allow: the robot lost the line at a setting of 170,
  and a lost line ends the run.
- **A speed term (`KD_DISTANCE`) in place of a moving reference**: it holds a speed but not the position
  the follower's `profileStep` is already ahead of; it would have to be on for every part that uses the
  distance loop.
- **Change the line for every run**: the explore and the safe run have run on the line as it is.
