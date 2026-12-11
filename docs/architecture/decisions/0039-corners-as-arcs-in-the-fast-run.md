# 0039: The fast run takes its corners as arcs

- **Status:** Accepted
- **Date:** 2026-12-07

## Context

[0038](0038-the-safe-run-verifies-and-the-fast-run-trusts.md) gives the fast run the kept map and no
exploring. What is left to spend time on is how it drives the route. In the host world the stop-and-pivot
fast run (250 mm/s, 600 mm/s^2) takes about 71 s over Section B (mean of 60 mazes): about 19 corners per
run, each a brake to rest, a stand, a pivot, a settle and a start from rest.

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
  Arcs need `p.step.arc.on` and a frozen map, which only a kept drive has; the run falls back to
  stop-and-pivot when the corner is found too late to brake to the arc speed.
- **The wall ahead places the entry** (`frontLogic`), from the first steady echo, not only once it is within
  braking distance: odometry alone left the entry 20-40 mm out on long straights, and an error in the
  entry is the same error sideways at the exit. A side edge seen before the walls are sampled retargets the
  entry too; at the fast run's 110 mm lead none is, the corner tile's boundary coming after the sampling.
  Only where the kept map has a wall straight on in the corner tile, and only within half a tile of the
  planned entry in all: at a corner open ahead the wall seen is a tile beyond, and on the robot the
  smoothed wall position crept out to it a step at a time and the arc came a tile late.
- **Rolling yaw feedforward** (`FEEDFORWARD_PWM_PER_DPS_ROLLING`, from the wheel feedforward and half the
  track, 1.71 against the pivot's 1.3), used when `MotionTarget::rolling` is set, by arcs only. With the
  pivot's gain the heading lagged and 4 of 6 mazes ended in a wall; with it, 11 of 12 were clean before the
  entry was anchored to the wall.
- **Straight speed, acceleration, arc speed and radius are settings** (`KEPT_FAST_ARC_*`,
  `KEPT_FAST_SPEED_MM_S`, `KEPT_FAST_ACCEL_MM_S2`; `keptLeadFit` after changing them) and are swept by
  `tools/arc_sweep/` on kept Section B maps in the host world.
- **The fast run's defaults are arcs on**: 450 mm/s straights at 1000 mm/s^2, arcs at 225 mm/s on a 130 mm
  radius (100 mm in the host sweep below; half the tile on the robot), up to 8 in a row (`KEPT_FAST_*`).
  350 mm/s, 600 mm/s^2 and 175 mm/s arcs ran clean on the robot on 2026-12-08; the raised values are not
  yet run. The quicker 250 mm/s arc (462 mm/s at the outer wheel, against
  323) is left for after the robot's first arcs.
  The safe run and the exploring run have no arcs. If the robot will not keep to them, turn them off with
  `KEPT_FAST_ARCS` and the fast run is the stop-and-pivot run again.

## Consequences

Measured in the host world with `tools/arc_sweep/`, 60 mazes (seeds 1-62, the two whose exploring did not
finish left out), mean finish time of a clean run:

| cruise | accel | arc speed | radius | chain | outer wheel | clean | mean |
|---|---|---|---|---|---|---|---|
| 250 | 600 | pivots | | | | 59/60 | 71.4 s |
| 350 | 600 | 250 | 100 | 8 | 462 mm/s | 59/60 | 29.2 s |
| 400 | 600 | 250 | 100 | 8 | 462 mm/s | 58/60 | 28.1 s |
| 350 | 600 | 175 | 100 | 8 | 323 mm/s | 57/60 | 35.8 s |
| 350 | 600 | 200 | 130 | 8 | 330 mm/s | 56/60 | 33.8 s |
| 250 | 600 | 250 | 130 | 1 | 413 mm/s | 59/60 | 47.2 s |

The default (350, 175, 100, 8) loses three of these mazes (seeds 8, 33, 49): an arc ends about 30 mm off the
tile's centre, the robot runs into the corridor beyond and the run ends in `StuckStep`. On seeds 500-559 the
default is clean in 59 of 60, mean 35.9 s.

- The gain is the stops: the best settings take roughly 60 % off the host time. A corner costs about
  2-2.5 s as a stop and pivot at 250 mm/s.
- Deeper chains are quicker (no pivot at all) but touch a wall in one or two mazes in 60. `chainMax` 1 leaves
  pivots whose lateral error after the arc (up to 20 mm) the wall steering has no room to remove.
- The outer wheel of a 250 mm/s arc of 100 mm radius must reach 462 mm/s. The speed feedforward alone
  allows about 640 mm/s on the left wheel and 530 on the right before the duty tops out
  (`MOTOR_PWM_TOP`, `FEEDFORWARD_*`). What the motors really reach under load is not measured.
- A robot held by a wall (a wall the kept map lacks) must not carry on: an arc whose gyro heading is 30 degrees
  behind its reference is `Stuck`. A straight does not have the same check yet: its odometer also runs on
  while the wheels turn against a wall, so a fast run held in a straight can reach the finish tile by
  odometry. Known limit; the next change.
- Known limit: an arc approach does not stop for a wall the kept map lacks; the robot touches it before
  the heading rule ends the run. A stop for one ahead was tried and taken back out: on the robot a stray
  echo off a wall's end, nearer than the corner, is common at an arc's exit, and would stop a run whose map
  is right.
- **An arc starts where the robot reaches its entry**, not where its profile does: on the robot the wheels
  ran 15-25 mm ahead of the profile at the end of a straight, and the arc began late. Its heading integral
  is dropped once the error changes side (`MotionTarget::unwindTurn`, as a pivot's is).
- The `MotionTarget` grows two fields and `MotionControlParams` one; `CellExplorer` grows an `Arc`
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
