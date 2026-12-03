# 0028: Creep clear of a wall a pivot jams on, and turn again

- **Status:** Accepted
- **Date:** 2026-11-30

## Context

The explorer turns by pivoting on the spot. A pivot swings the robot's rear corners 110 mm from the
middle of the axle (CAD), the farthest point of its outline; the front reaches 96-99 mm. The team's
corridors are 245-258 mm wide, so a centred robot's rear corners have 12-19 mm to spare, and a stop a
little off the centre can touch. ADR 0025 recorded the tail touching in a dead end on the robot.

With the robot's outline in the host world (a wall stops it, the wheels slip), contacts in pivots
showed up in a few runs in every thirty, always a rear corner part way round: on the wall behind, or
on the side wall away from the turn. A jammed pivot then either made no progress (`StuckTurn` after
the retries, each retried in place and jamming the same way) or pushed hard enough to trip the
motor stall cut-out first (`Stall`). Either ended the run.

## Decision

A turn that jams, by making no progress or by stalling the motors, creeps `SECTION_A_TURN_FREE_MM`
(15 mm) along the heading it has reached and turns again (`cellExplorerTurnJammed`). Part way round
the robot faces away from both the wall behind and the side away from the turn, so forward moves a
rear corner off both. The last of `SECTION_A_TURN_RETRIES` backs twice as far instead, for a front
corner. Then `StuckTurn`, as before.

A stall in a pivot of the explorer the running part uses is such a jam: the motors are cut for that
tick, as for any stall, and the turn is retried. Any other stall ends the run as before.

The host world's outline is on for every test.

## Consequences

- A robot standing 20 mm off the centre toward a wall jams its first pivot and goes on (tested); the
  gyro-error run, which touched a wall in a pivot, finishes.
- From a stop more than ~20 mm off the centre a pivot can still jam past its retries. In the host
  world's 250-272 mm tiles (corridors down to 241 mm) that is one Section B run in 24 or fewer; in the
  measured 254-267 mm, none. The map is never left wrong by it.
- The motor stall cut-out no longer ends a run that stalled in such a pivot; it still cuts the motors.
- Tried and dropped: turning back off the wall before the creep (the robot's weak right wheel then
  does not start on a 15 mm move: it needs duty 250 to break loose), and a forward creep that backs
  off when it is itself blocked (it moved the robot toward the wall).

## Alternatives considered

- **Stop a few mm ahead of the centre before a pivot**, since the rear reaches farther than the
  front. In the host world it left the robot off the centre across the next corridor and made
  contacts more frequent.
- **Turn while moving** (a curve, no pivot): no corner sweeps past the walls. The lasting answer, and
  a larger change of its own.
