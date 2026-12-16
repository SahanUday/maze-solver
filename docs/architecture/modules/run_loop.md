# run_loop

One control tick of a run: sensor data in, drive command out. [main.cpp](../../../src/main.cpp) only reads the
hardware, calls this, and applies the result.

- **Code:** [RunLoop.h](../../../include/mission/RunLoop.h)
- **Tests:** [test_run_loop](../../../test/unit/test_run_loop/)

## One tick

```mermaid
flowchart TB
    rs["RobotState"] --> p["perceive()"]
    p --> m["mission manager<br/>starts the run on 'go', steps the part"]
    m --> s["note a map save if one is due"]
    s --> c["DriveCommand + heading correction"]
```

When a save is due, `main.cpp` cuts the motors instead of applying the command, saves with the robot standing,
and carries on from rest.

## Interface

| Function | Does |
|---|---|
| `runLoopInit(rl, imuPresent, lineCal, parts)` | a run not yet started; no gyro = failed |
| `runLoopSelect`, `runLoopPanelMode` | set the run up for the DIP setting while it waits |
| `runLoopTick(rl, state, go, headingFixDeg)` | one tick, returns the `DriveCommand` |
| `runLoopSetStore`, `runLoopSaveDue`, `runLoopSave` | the EEPROM the maps go to, and saving them |
| `runLoopPanelRun` | the run's state as the LEDs show it |

A safe or fast run without usable maps is refused. Only an explore run may save new
maps; a safe run may save its corrections.

## Guarantees

- `RobotState` is only read.
- A command with `enable` false leaves the motors coasting: before the start, without a gyro, after a fault.
- The motors are driven only through the returned command.
