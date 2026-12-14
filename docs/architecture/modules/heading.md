# heading

Turns the gyro's raw yaw rate into the robot's heading.

- **Code:** [Heading.h](../../../include/motion/Heading.h) (arithmetic),
  [heading_estimator.cpp](../../../src/app/heading_estimator.cpp) (on the robot)
- **Tests:** [test_heading](../../../test/unit/test_heading/)

## How it works

```mermaid
flowchart LR
    boot["boot, robot still"] -->|average the rate| bias["bias"]
    bias --> chk{"samples<br/>scatter little?"}
    chk -->|no, retry| boot
    chk -->|yes| run["each tick:<br/>heading += (raw - bias) x dt"]
```

A gyro measures a rate, so the heading is its sum over time, and a small constant offset (the bias) grows without
limit. The bias is measured at every boot and subtracted.

## Interface

| Function | Does |
|---|---|
| `gyroBiasReset`, `Accumulate`, `Finish` | measure the bias; `Finish` fails with too few or too scattered samples |
| `headingUpdate(heading, bias, raw, dtMs)` | add one tick; does nothing until the bias is ready |
| `headingSet(heading, deg)` | overwrite, used to correct the heading from the walls |
| `headingWrapDeg(deg)` | fold into [-180, 180) |
| `headingEstimatorRezero()` | measure the bias again (bench firmware) |

## Design choices

- **Stillness check.** If the robot is moved during the capture, the bias is wrong and the heading drifts for the
  whole run. A capture whose samples scatter too much is rejected and repeated. Still, it scatters about 3
  counts; turned by hand, hundreds. If every attempt fails (`GYRO_BIAS_MAX_ATTEMPTS`), the heading stays at 0:
  keep the robot still and reset it.
- **The bias is never a constant in the code:** it changes with the chip and its temperature.
- **Drift is corrected from the walls** during the run ([step_cell](step_cell.md)).

## Measured

At rest the heading drifts 2.4° to 4.8° in 10 minutes, and the scale is within 0.2 % of nominal. Data:
[calibration note](../../calibration/gyro-and-accelerometer-compact-chassis.md).
