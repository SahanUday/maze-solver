# mission_manager

Runs the course part by part and owns the one motion controller.

- **Code:** [MissionManager.h](../../../include/mission/MissionManager.h),
  [Parts.h](../../../include/mission/Parts.h), [MissionParams.h](../../../include/mission/MissionParams.h),
  [RunStart.h](../../../include/mission/RunStart.h), [Fault.h](../../../include/mission/Fault.h)
- **Tests:** [test_mission](../../../test/unit/test_mission/) (start and refusal rules, kept runs, the line)

## Parts

```mermaid
stateDiagram-v2
    direction LR
    [*] --> WaitStart
    WaitStart --> AExplore: go
    AExplore --> AProve
    AProve --> AExit
    AExit --> Line
    Line --> BEntry
    BEntry --> BExplore
    BExplore --> BProve
    BProve --> Done
```

| Part | Does | Ends when | Detail |
|---|---|---|---|
| `AExplore` | explores Section A | on the marker's tile, the way out read | [cell_explorer](cell_explorer.md), [marker_exit](marker_exit.md) |
| `AProve` | proves the path to the marker | no edge can shorten it | [prove](prove.md) |
| `AExit` | back to the marker, out over the gap | the line is seen | [marker_exit](marker_exit.md) |
| `Line` | follows the line | board ends, or walls on both sides | [line_follow](line_follow.md) |
| `BEntry` | drives onto the entry tile | on its marker | [bridge_entry](bridge_entry.md) |
| `BExplore` | explores Section B | on the finish tile | [section_b](section_b.md) |
| `BProve` | proves the path to the finish | proved | [prove](prove.md) |

Why parts: each can be tested alone on the robot, and each ends on something the robot **senses**, never on a
clock or a position.

## Choosing the parts

`RUN_PART_FIRST` and `RUN_PART_LAST` in [Run.h](../../../include/spec/tuning/Run.h) pick the stretch the
firmware runs; the competition uses all seven. The [README](../../../README.md) lists useful selections.

- `AProve`, `AExit` and `BProve` carry on a map, so they can't be first.
- Without a line calibration the run ends after `AExplore`.
- A selection that can't run fails with `BadConfig`.
- On the saved maps (safe and fast runs) the range is `AExit` to `BExplore` ([kept_run](kept_run.md)).

## How a tick works

Each tick the running part reports one of:

| Status | Meaning |
|---|---|
| `Running` | call again |
| `Done` | the next part starts next tick |
| `HandOver` | ended while moving: the next part acts in this same tick, so the robot doesn't stop |
| `Fault` | the run ends; `fault` says why |

- After the last part the motors are held at zero duty (brake) and nothing is steered, so a robot picked up and
  turned by hand is not driven back.
- A stalled controller is a fault, except in a pivot, where the explorer creeps clear and turns again.
- **No run ends on time.** The manager has no clock; the officials time the trial.

## Interface

| Function | Does |
|---|---|
| `missionReset`, `missionFail` | start over; fail for a missing precondition |
| `missionTick(ms, params, perception, go)` | the start, then the parts; returns the `DriveCommand` |
| `missionStep(ms, params, perception)` | the same without the start latch |
| `missionTakeHeadingFix(ms)` | gyro correction measured from the walls, to apply every tick |
| `missionParams()` | every setting at its `spec/` value |

The status line's phase numbers are `MissionPhase`; new values are added last so old logs still read.

## Faults

The serial log prints the fault as a number.

| No. | Fault | Meaning |
|---|---|---|
| 1 | `NoImu` | no gyro |
| 2 | `NoRoute` | nothing left to explore, even after rescans |
| 3 | `StuckTurn` | a turn made no progress, retried |
| 4 | `StuckStep` | a step made no progress |
| 5 | `Stall` | motors pushing, nothing moving |
| 6 | `TooManyStops` | something keeps stopping the robot |
| 8 | `NoLine` | no way out of the marker tile, or no line past the gap |
| 9 | `LineLost` | line gone and not found again |
| 10 | `BadConfig` | the chosen parts can't run |
| 11 | `TargetUnreachable` | no checked path to the target |
| 12 | `MapMismatch` | safe run: the walls on the start or entry tile don't match the saved map |
| 13 | `NoMarker` | no entry marker where it can be |
