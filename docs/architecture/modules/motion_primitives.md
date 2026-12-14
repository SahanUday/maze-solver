# motion_primitives

The three basic moves: a straight along a held heading, a turn on the spot, and an arc round a corner.

- **Code:** [MotionPrimitives.h](../../../include/motion/MotionPrimitives.h)
- **Tests:** [test_motion_primitives](../../../test/unit/test_motion_primitives/)
- **Settings:** [Motion.h](../../../include/spec/tuning/Motion.h)

Each move is begun, then stepped once per tick. A step fills a `MotionTarget` for
[motion_control](motion_control.md) and returns `Running`, `Done` or `Stuck`. It never touches the motors.

## Moves

| Move | Functions | Done when |
|---|---|---|
| Straight | `straightBegin`, `straightExtend`, `straightRetarget`, `straightStep` | stopped within tolerance, or passed the end if it rolls on |
| Turn | `turnBegin`, `turnStep` | heading within tolerance for `TURN_SETTLE_MS` |
| Arc | `arcBegin`, `arcStep` | the odometer has gone round |

- `straightExtend` adds a tile without stopping; `straightRetarget` moves the end, but never closer than the
  robot can brake.
- A straight can run backwards (negative distance), and can start from a speed already running.

## Arcs

```mermaid
flowchart LR
    in["straight in<br/>braked to arc speed"] --> up["turn rate<br/>ramps up"] --> hold["constant<br/>turn"] --> down["ramps down"] --> out["straight out"]
```

The heading follows the distance **actually driven**, not time, so a robot that lags still turns on the path.
Ramping the turn rate (`rampFrac`) instead of jumping to it cut the heading error from 13° to under 5° on the
bench; the arc is made a little longer so it still ends on the right line.

## Stuck detection

There is no time limit on a move. It is `Stuck` when the error reaches no new low for `PATIENCE_MS`, so a slow
robot that is still closing in carries on. An arc is also `Stuck` when the gyro is 30° off the arc: held by a wall,
the wheels turn and the odometer alone would call the arc finished.
