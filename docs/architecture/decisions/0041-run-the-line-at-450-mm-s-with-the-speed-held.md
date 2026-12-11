# 0041: Run the line at 450 mm/s with the speed held, in every run

- **Status:** Accepted
- **Date:** 2026-12-08

## Context

Robot runs on the competition arena, 2026-12-08, from the line's start to Section B:

- At the foot of the ramp into Section B there is a small bump. The front caster climbs first, the robot
  rocks on its two casters and the drive wheels spin free. It stuck at 200, 230 and 275 mm/s (260 got over
  once, 300 was mixed). The caster cannot be changed; speed carries the robot over.
- With the speed set by feedforward alone, a setting of 130 mm/s averaged 217-221 mm/s.
- With `KP_LINE` 0.3 and `KD_LINE` 0.15 the line was 12-16 mm off the array's middle on average.

[0040](0040-hold-the-line-speed-in-the-fast-run.md) added the held speed for the fast run and left the
values to be raised from a robot log. The explore and the safe run need the same speed to get up the ramp.

## Decision

- **Every run** holds the line speed (`LINE_HOLD_SPEED`, `LINE_HOLD_LAG_MM` 20 mm) and runs it at
  `LINE_SPEED_MM_S` 450 with `LINE_ACCEL_MM_S2` 500. The fast run keeps its own constants
  (`KEPT_FAST_LINE_*`), set to the same values.
- `KP_LINE` 0.9, `KD_LINE` 0.3, `LINE_STEER_MAX_DEG` 25. The speed drops only past
  `LINE_SLOWDOWN_FROM_MM` (20 mm) of line error, to 43 % at 28 mm.
- Under `LINE_CORNER_ERR_MM` (22 mm) of error, steering may not slow a wheel below half the drive
  (`MotionTarget::forwardOnly`), so a rocking robot does not have one wheel reverse.
- A heading integral that points against the error is dropped while following (`unwindTurn`), so what an
  arc wound up does not carry on past it.
- A robot asked to roll but held below 50 mm/s for 100 ms gets extra duty, up to 200 of 799
  (`boostDuty`), and twice the usual stall time.
- Off marker A's tile the drive to the line stays at 130 mm/s (`LINE_APPROACH_SPEED_MM_S`), as does the
  drive onto Section B's entry tile (`ENTRY_SPEED_MM_S`).

## Consequences

- Four runs of four at 450 reached Section B with no fault; the line took 8.9-9.1 s, against 16-18 s that
  morning. The line was briefly lost at the sharp corner in every run and found again by the search.
- The extra duty does nothing for wheels that spin free: the odometer then reads a normal speed.
- The arcs are followed 24-28 mm off the array's middle.
- The values were found on one arena and one battery. The explore and the safe run have not been run
  end to end with them, nor has the fast run.
- In the host world 450 mm/s fails tests that pass at 130. The host's wheels do not match the robot's
  (91 mm/s for a setting of 130, against 217-221), so it is not known which of the two is right.

## Alternatives considered

- **Change the caster**: not possible now.
- **More duty only at the bump, at a low speed**: tried; the wheels spin free there, so duty does not move
  the robot.
- **The speed for the fast run only**: the explore and the safe run cross the same ramp.
