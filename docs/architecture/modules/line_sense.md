# line_sense

Calibrates the IR array channel by channel and turns raw counts into "how dark" and "black or not".

- **Code:** [LineSense.h](../../../include/sense/LineSense.h); the values in
  [spec/tuning/LineSensor.h](../../../include/spec/tuning/LineSensor.h)
- **Tests:** [test_line_sense](../../../test/unit/test_line_sense/)

## Interface

| Function | Does |
|---|---|
| `lineCalibrationReset`, `Accumulate`, `Finish` | learn each channel's white and black while passing over both |
| `lineCalibrationFromSpec()` | the calibration this build carries |
| `lineCalibrationUsable(cal)` | one bit per channel that has enough contrast |
| `lineCalibrationLooksReal(cal)` | rejects a capture from an array that was not powered |
| `lineNormalize(cal, counts, norm)` | 0 (white) to 255 (black) per channel |
| `lineMaskUpdate(norm, previous)` | one bit per black channel, with hysteresis |

## How it works

```mermaid
flowchart LR
    raw["raw counts"] --> n["normalize<br/>0 = white, 255 = black"]
    n --> m["mask<br/>on above one level,<br/>off below a lower one"]
    cal["calibration<br/>white and black per channel"] --> n
```

- A channel is usable if its black and white differ by at least `LINE_CAL_MIN_SPAN_COUNTS`; a calibration run
  that saw only one colour fails.
- The only division is done once, at the end of calibration: normalizing is a multiply and a shift.
- Between the two mask levels a channel keeps its old state, so it does not flicker at the edge of a line.

## Calibration

The white and black counts are constants in the build. They are measured with the
[bench firmware](../../../tools/bench/README.md), which prints them for copying into `spec/`. Calibrate again after
changing the mounting height, the floor or the lighting.
