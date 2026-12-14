# motion_profile

A trapezoid speed profile: speed up, cruise, brake as late as possible.

- **Code:** [MotionProfile.h](../../../include/motion/MotionProfile.h)
- **Tests:** [test_motion_profile](../../../test/unit/test_motion_profile/)

## Interface

`profileStep(v, remaining, vMax, accel, vEnd, dtS, decel)` returns the next speed. `remaining` is the signed distance
(mm) or angle (deg) left, and `vEnd` the speed to arrive with: 0 stops, `vMax` passes through.
`decel` is optional: braking can be harder than speeding up (the fast run).

## How it works

```
speed
 vMax |      _______________
      |     /               \
      |    /                 \___ vEnd
      |   /
    0 +--------------------------------- distance
```

The speed aimed for is the lower of `vMax` and `sqrt(vEnd² + 2 x decel x remaining)`, approached by at most
`accel x dt` per tick going up and `decel x dt` going down. Close to the target it lands exactly on it, so the profile can't rock back and forth.

It runs on the **reference**, not on the measured robot: [motion_control](motion_control.md) makes the robot
follow that reference.
