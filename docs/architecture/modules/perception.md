# perception

Builds one `Perception` from the raw `RobotState` each tick. Everything above this point works on it.

- **Code:** [Perception.h](../../../include/sense/Perception.h), [Tilt.h](../../../include/sense/Tilt.h)
- **Tests:** [test_perception](../../../test/unit/test_perception/), [test_tilt](../../../test/unit/test_tilt/)

## Interface

| Function | Does |
|---|---|
| `perceiverReset`, `perceiverSetCalibration` | state kept between ticks; the IR calibration loaded at boot |
| `perceive(pc, state, params, out)` | fills `Perception` |
| `arrayPosMm(motion)` | where the IR array's sensing line is on the odometer (ahead of the axle) |
| `inclineCounts(imu, level)` | nose-up slope, in accelerometer counts |

## What it produces

```mermaid
flowchart LR
    rs["RobotState"] --> motion["motion<br/>distance, speed,<br/>heading, yaw rate"]
    rs --> walls["walls<br/>wall_sense"]
    rs --> line["line<br/>line_sense, line_view"]
    rs --> floor["floor class and white run<br/>floor_pattern"]
    rs --> inc["incline"]
```

Links: [odometry](odometry.md), [wall_sense](wall_sense.md), [line_sense](line_sense.md),
[line_view](line_view.md), [floor_pattern](floor_pattern.md).

## Protecting against bad readings

| Problem | Handling |
|---|---|
| One stray side echo | each side reading is the median of its last three distinct echoes |
| A frozen sensor | a reading that does not change at all over 60 mm of travel is dropped |
| Both side sensors silent | `sideBlindMs` counts how long |

Freezing is judged by distance travelled, not time: a robot standing beside a wall reads the same value for as
long as it stands. The front is not median-filtered, because the step logic needs to see every echo.

## Incline

The forward accelerometer axis minus its level reading. A threshold in counts finds the ramp with no
trigonometry. It is only valid at steady speed: braking and accelerating look like a slope too.
