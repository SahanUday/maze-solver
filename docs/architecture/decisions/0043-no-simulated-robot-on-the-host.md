# 0043: No simulated robot on the host

- **Status:** Accepted
- **Date:** 2026-12-09

## Context

The host tests ran the mission in a simulated arena with modelled wheels, sensors and wall contact.
Most of the model's numbers were never measured. At a line speed setting of 130 mm/s it drove about
91 mm/s, the robot 217-221 mm/s. With the wheel values measured on 2026-12-08 put in, 14 of its 77
tests failed; with idealised wheels, 26. Its failures led to firmware changes the robot did not need,
and it passed code that failed on the robot. The robot is now available for testing.

## Decision

Remove the simulated robot and arena, and every test that needs them. Host tests check logic only.
Driving, turning, line following and whole runs are verified on the robot, from serial logs saved
over USB.

The mission's orchestration (`CellExplorer.h`, `MissionManager.h`, `MarkerExit.h`, `BridgeEntry.h`)
is left out of the 90% coverage floor, which still holds for the rest.

## Consequences

- A change to exploring, proving, the way out or the entry to Section B is first checked on the robot.
  A mistake there can cost a robot run.
- Rare faults that need thousands of runs to appear, such as a stop that never ends, are no longer
  searched for.
- Constants tagged `[HOST MODEL]` keep the tag until they are checked on the robot.
- Earlier ADRs cite suites and results of the host simulation; those no longer exist.

## Alternatives considered

- **Calibrate the model.** The measured wheel values alone broke 14 tests, and the sensor, contact and
  ramp numbers are still unmeasured.
- **Keep it, not blocking merges.** It would still be run, read and acted on.
- **A robot that moves exactly as told.** Possible for the explorer's decisions; not built.
