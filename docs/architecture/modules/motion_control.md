# motion_control

Makes the robot follow a target: turns "be here, at this heading" into left and right motor duty.

- **Code:** [MotionControl.h](../../../include/motion/MotionControl.h),
  [MotionTypes.h](../../../include/motion/MotionTypes.h), [DriveCommand.h](../../../include/motion/DriveCommand.h)
- **Tests:** [test_motion_control](../../../test/unit/test_motion_control/)
- **Settings:** [Motion.h](../../../include/spec/tuning/Motion.h)

## Interface

| Function | Does |
|---|---|
| `motionControlStep(mc, params, target, feedback, dtMs)` | one tick: duty for both wheels |
| `motionControlReset(mc)` | clear everything, including a stall |
| `motionControlClearIntegrals(mc)` | new move: forget the integrals |

## The loop

```mermaid
flowchart LR
    ref["target<br/>distance and heading"] --> lin["distance PID<br/>(odometer)"]
    ref --> ang["heading PID<br/>(gyro)"]
    ff["feedforward<br/>speed, friction, yaw rate"] --> lin
    ff --> ang
    lin --> mix["left = linear - angular<br/>right = linear + angular"]
    ang --> mix
    mix --> mot["motors"]
```

Two independent loops, mixed into the two wheels. Turns are closed on the gyro, so they don't depend on the
track width or on wheel slip.

## Design choices

| Choice | Why |
|---|---|
| Feedforward from speed and friction | the wheels need much more duty to start than to keep rolling; without it a move ends short |
| Integrals are limited, and cleared on a new move | no wind-up carried between moves |
| In a pivot, an arc and the tile after it, or on the line, an integral pushing the wrong way is dropped | it would swing past the target and hunt |
| While following a line, steering cannot slow a wheel below half speed, except in a sharp corner (`forwardOnly`) | the robot keeps rolling through bends |
| Extra duty when asked to move but standing (`boostDuty`) | gets over the bump at the foot of the ramp |
| Right wheel scale `ffScaleR` | the two motors are not identical |
| Own feedforward for arcs (`ffPwmPerDpsRolling`) | a rolling turn scrubs the tyres less than a pivot |

## Stall protection

If a wheel is driven hard while the robot neither moves nor turns for `stallTimeMs`, the output latches to zero
until reset. The mission treats a stall as a fault, except in a pivot, where it frees itself and tries again
([cell_explorer](cell_explorer.md)).
