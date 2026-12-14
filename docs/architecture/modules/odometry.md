# odometry

Turns the two encoder counts into distance travelled and speed.

- **Code:** [Odometry.h](../../../include/sense/Odometry.h)
- **Tests:** [test_odometry](../../../test/unit/test_odometry/)

## Interface

| Function | Does |
|---|---|
| `odometryReset(odo)` | start again from zero |
| `odometryUpdate(odo, countL, countR, mmPerCount, dtMs)` | add one tick; the first call only records the counts |

`Odometry` holds `distMm` (signed, since reset) and `speedMmS` (low-pass filtered).

## How it works

Distance is the mean of the two wheels, so turning on the spot adds nothing. It is computed from the summed
counts, not by adding up steps, so rounding does not build up over a run. `mmPerCount` comes from the wheel
diameter and counts per turn in [Robot.h](../../../include/spec/measurements/Robot.h); on the floor the
odometer agrees with a tape measure to under 1 %.
