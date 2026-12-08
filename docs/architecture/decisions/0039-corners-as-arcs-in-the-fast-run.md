# 0039: The fast run takes its corners as arcs

- **Status:** Proposed
- **Date:** 2026-12-07

## Context

[0038](0038-the-safe-run-verifies-and-the-fast-run-trusts.md) gives the fast run the kept map and no
exploring. What is left to spend time on is how it drives the route. In the host world the stop-and-pivot
fast run (250 mm/s, 600 mm/s^2) takes about 70 s over Section B (mean 69.3 s over 30 mazes, 73.4 s over
60 more): about 18 corners per run, each a brake to rest, a stand, a pivot, a settle and a start from rest.

A corner can instead be a quarter circle through its tile that the robot rolls through without stopping.
This needs a map that is trusted (so the corner is known a tile ahead) and a wall layout the arc fits in,
so it is for the fast run only (`mapFrozen`, target mode).

The robot is not here and no maze is stored: everything below is the host world's. It has no tyre scrub,
no battery sag and no measured yaw feedforward, and its motors reach any speed the duty allows.

## Decision

- **An arc is a primitive** (`Arc`, `arcBegin`, `arcStep` in `MotionPrimitives.h`): a quarter circle of
  radius `R = min(radiusMm, pitch/2)` through the corner tile, from `R` short of its centre to `R` past it.
  The speed reference holds the arc's speed; the heading reference and yaw rate follow the *odometer* through
  the arc, not the reference, so a robot that lags its reference at the entry still turns on the path. The
  move in brakes to the arc speed, the move out starts at it, on the arc's reference (no integral reset).
- **The explorer looks one tile ahead** (`cornerAfter`, using the same route lookahead as the roll-through)
  and, when the next centre is straight on and the one after is a corner, rolls through to the arc's entry
  instead of the centre. `chainMax` limits arcs in a row; the next corner after that is a stop and pivot.
  Arcs need `p.step.arc.on`, a frozen map and a target; the run falls back to stop-and-pivot when the corner is
  found too late to brake to the arc speed.
- **The wall ahead places the entry** (`frontLogic`), from the first steady echo, not only once it is within
  braking distance: odometry alone left the entry 20-40 mm out on long straights, and an error in the
  entry is the same error sideways at the exit. Side edges retarget the entry too.
- **Rolling yaw feedforward** (`FEEDFORWARD_PWM_PER_DPS_ROLLING`, from the wheel feedforward and half the
  track, 1.71 against the pivot's 1.3), used when `MotionTarget::rolling` is set, by arcs only. With the
  pivot's gain the heading lagged and 4 of 6 mazes ended in a wall; with it, 11 of 12 were clean before the
  entry was anchored to the wall.
- **Straight speed, acceleration, arc speed and radius are settings** (`KEPT_FAST_ARC_*`,
  `KEPT_FAST_SPEED_MM_S`, `KEPT_FAST_ACCEL_MM_S2`; `keptLeadFit` after changing them) and are swept by
  `tools/arc_sweep/` on kept Section B maps in the host world.
- **The fast run's defaults are arcs on**: 350 mm/s straights at 600 mm/s^2, arcs at 175 mm/s on a 100 mm
  radius, up to 8 in a row (`KEPT_FAST_*`). That is the setting whose outer wheel (323 mm/s) stays near
  the ceiling worked out for the motors; the quicker 250 mm/s arc (462 mm/s outer) is not the default.
  The safe run and the exploring run have no arcs. If the robot will not keep to them, turn them off with
  `KEPT_FAST_ARCS` and the fast run is the stop-and-pivot run again.

## Consequences

Measured in the host world, 60 mazes (seeds 500-559, 59 of 60 clean for the baseline), mean finish time of a
clean run, `0` pivots meaning every corner an arc:

| cruise | accel | arc speed | radius | chain | outer wheel | clean | mean |
|---|---|---|---|---|---|---|---|
| 250 | 600 | pivots | | | | 59/60 | 73.4 s |
| 350 | 600 | 250 | 100 | 8 | 462 mm/s | 59/60 | 29.3 s |
| 400 | 600 | 250 | 100 | 8 | 462 mm/s | 58/60 | 28.5 s |
| 350 | 600 | 175 | 100 | 8 | 323 mm/s | 59/60 | 35.9 s |
| 350 | 600 | 200 | 130 | 8 | 330 mm/s | 57/60 | 33.1 s |
| 250 | 600 | 250 | 130 | 1 | 413 mm/s | 55/60 | 48.5 s |

Re-run on the same 60 mazes after merging main's quickest-route drive (#115), with the heading rule below
(`ARC_STUCK_HEADING_DEG`): stop and pivot 59/60 and 71.4 s; the default (350, 175, 100, 8) 57/60 and 35.8 s.
The three mazes that touch a wall (seeds 8, 33, 49) end an arc about 30 mm off the tile's centre and rub the
corridor beyond it. The earlier build of this change gives 56/60 in the same tool, so the table above is
from a configuration that was not reproduced afterwards; treat its clean counts as 56-59 of 60.

- The gain is the stops: the best settings take roughly 60 % off the host time. A corner costs about
  2-2.5 s as a stop and pivot at 250 mm/s.
- Deeper chains are quicker (no pivot at all) but touch a wall in one or two mazes in 60. `chainMax` 1 leaves
  pivots whose lateral error after the arc (up to 20 mm) the wall steering has no room to remove.
- The outer wheel of a 250 mm/s arc of 100 mm radius must reach 462 mm/s. The robot's duty ceilings,
  worked out from the feedforward constants and not measured, are about 319 mm/s on left turns and 389 on
  right: the settings with an outer wheel near 330 mm/s are the ones to try first on the robot.
- A robot held by a wall (a wall the kept map lacks) must not carry on: an arc whose gyro heading is 30 degrees
  behind its reference is `Stuck`. A straight does not have the same check yet: its odometer also runs on
  while the wheels turn against a wall, so a fast run held in a straight can reach the finish tile by
  odometry. Known limit; the next change.
- The `MotionTarget` and `MotionControlParams` each grow a field; `CellExplorer` grows an `Arc`
  (two explorers per mission).
- Nothing about the exploring runs or the safe run changes (arcs need a frozen map).

## Alternatives considered

- **Faster pivots and a shorter stand** instead: capped by the standing reads and the settle (about 1 s a
  corner); the arc removes the corner's stop altogether.
- **Heading and yaw rate from the reference**, as a straight does: an entry that is `lag` mm behind turns
  `lag` mm early on the path, which came out as a lateral error at the exit of the same size.
- **A distance reference held on the odometer through the arc**: tried, no better (21/30 against 24/30).
- **Arcs on every corner, including exploring**: the explorer must read the corner tile's walls, and cannot
  while rolling through it.
