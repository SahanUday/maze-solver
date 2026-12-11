# line_profile

The shape of the line, recorded by one run and used by the fast run to look ahead.

- **Code:** [LineProfile.h](../../../include/motion/LineProfile.h), used by `runLine()` in
  [MissionManager.h](../../../include/mission/MissionManager.h)
- **Tests:** [test_line_profile](../../../test/unit/test_line_profile/)

## Why

The IR array sees only what is just under it. A run that knows the line's shape can drive the straights fast,
slow down **before** a bend, and take a sharp corner without searching for the line.

```mermaid
flowchart LR
    ex["Explore / safe run<br/>follows the line,<br/>records its heading"] --> ee["EEPROM"] --> fast["Fast run<br/>reads it and<br/>looks ahead"]
```

## The record

One heading every 60 mm, relative to the heading where the line began, in 2° steps: one byte per sample, 72
samples (4.3 m). Distances start where the array first has the line, past the gap, so errors from Section A
don't count.

The safe run keeps the old record if its own is much longer (it wandered or lost the line).

## What the fast run does with it

| Function | Use |
|---|---|
| `lineProfileSpeedCap` | fast on straights (650 mm/s), slowed before bends in time to brake |
| `lineProfileSteerAhead` | starts turning as the bend begins |
| `lineProfileCornerRate` | in a tight bend, drives the recorded turn rate |
| `lineProfileCornerAhead` | finds a right-angle corner to drive as one arc |

**The planned corner:** near a recorded right angle the robot follows the line as usual until the array sees it
turn away, then drives one arc of a known radius through the recorded angle and picks up the line again. Each
corner is taken once.

Without a record, or past its end, the line is followed normally. Settings: `KEPT_FAST_LINE_*` in
[KeptRun.h](../../../include/spec/tuning/KeptRun.h).

On the robot (2026-12-09) this took the line from 7.5 s to 6.2 s. The runs behind each setting are in the
[tuning note](../../calibration/2026-12-09-fast-run-tuning.md).
