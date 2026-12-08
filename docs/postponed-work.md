# Postponed work

What the cleanup and refactoring of November 2026 (PRs #46-#52) left for later, why each piece
waits, and what is needed to finish it. This is a to-do list, not a design: when a piece is built,
its facts go into `architecture/` and this entry is deleted.

## Needs the robot or a decision first

| Item | Why it waits | Needed to finish it |
|---|---|---|
| **D1 - incline level at boot** | It changes what counts as "level", so it cannot be called safe without a ramp check. `InclineLevel` (`sense/Tilt.h`) and `perceiverSetLevel()` exist and are tested; nothing calls them. | Capture the level in the gyro-bias window (`src/app/heading_estimator.cpp`) and hand it to the perceiver. On the robot: read the tilt on level ground and on the ramp, and check `RAMP_INCLINE_COUNTS` still fits. |
| **D2 - IR calibration at the arena** | The bench firmware (`env:bench`: `k`, `f`, `save`) writes the stored calibration, but that means flashing it, calibrating, and flashing the mission back, which may not be allowed at the arena. The mission itself can load a calibration from EEPROM but cannot make one. It needs hardware choices. | The CAL position of the DIP bank is decoded by the panel (`panel/PanelMode.h`) but refused until the mode is built (#67): it needs the sweep, the accept or reject and the LED outcomes. The capture (`lineCalibrationReset/Accumulate/Finish`) and `lineCalSave()` exist and are tested. On the robot: calibrate and follow the line under two lightings. |
| **D3 - emitters off (ambient sweep)** | New behaviour, not cleanup. `lineSensorsSetEmitters()` is unused. Each switch waits `IR_EMITTER_SETTLE_US` (1 ms) inside a 10 ms tick. Nobody has shown that ambient light matters. | A robot test of the line sensor under different lighting. If it does not matter, delete the function and its line in `modules/line_sensors.md`. |
| **R2 rest - route cost constants** | The proof and the safe and fast runs choose the way by estimated time ([0035](architecture/decisions/0035-cost-the-route-by-estimated-time.md), [kept_run](architecture/modules/kept_run.md)) from constants nobody has measured. | Measured motion times (#54) for the constants in `spec/tuning/RoutePlan.h`. |
| **Safe and fast run on the robot** | The safe run was run on the robot driving the way of fewest tiles. The way by estimated time, the looking for a way after a new wall, the stronger wall centring gain and the fast run's speeds and arcs are checked on the host only ([0038](architecture/decisions/0038-the-safe-run-verifies-and-the-fast-run-trusts.md)). | On the robot: a safe run and a fast run on a fresh trial 1; a safe run with one wall added across its way; how long the search takes at a stop. Before the fast run, one arc on open floor logging the duty difference against the gyro, and a 2 m odometer check. Then raise the arc speed, and set the line speed from a log of the line held. |
| **R4 rest - telemetry and operator I/O** | The `Telemetry` struct would change again with the Section B mission. A status line is about 100 characters against a 64-byte transmit buffer, so a print can block about 4 ms every 200 ms; nobody has measured whether that disturbs control. The button, the DIP bank and the LEDs are not wired yet (`spec/pins/Wired.h`), and the battery sense has no hardware. | A `Telemetry` struct filled by the mission and formatted in `src/app/telemetry.cpp`. On the robot: check the log's effect on control, then send it in pieces across ticks if it matters. A battery reading needs a divider on A9 (no divider is confirmed) and must not write `DIDR2` wholesale (see `architecture/ARCHITECTURE.md`). |
| **Wheel slip against a wall** | A corner that catches on a wall holds the robot while the wheels turn, so the odometer counts on and the explorer writes walls on tiles it never reached. In the host world every Section B run of 3,600 with a wrong map had such a contact ([record](calibration/2026-12-07-explore-speed.md)), and in one the robot left the maze and took the bridge board for the finish. Not seen on the robot. | A way to tell that the robot is not moving as its wheels say (for example the front sonar or the accelerometer against the odometer), tried on the robot. Then drop the excepted case in `test_section_b`. |

## To check on the robot

Nothing since the mid-evaluation run (tag `v0.1-section-a`) has run on the robot. One Section A run
should cover them all, with the same boot messages, status line, phase lines and LEDs as before:

- `src/app/` split out of `main.cpp` (#49).
- The maze library as a template on the maze size (#50).
- The Section A mission split into the explorer, the marker exit and the mission (#51). On the host
  every tick of the mission is identical before and after.
- `RunLoop` and `Perception` start handling (#52).
- The mission manager and the part model (INT-01): the start now lives in `RunStart` and `MissionManager`.
- The EEPROM layout (#63, [0030](architecture/decisions/0030-one-eeprom-layout-for-the-calibration-and-the-maps.md)):
  the first boot moves the stored calibration into it (`store: line calibration moved into the layout`)
  and the line is followed as before; a power cycle keeps it (T10). The save time (#54) and the LEDs
  solid while the robot stands still for it can be checked only once Section B reaches its
  finish on the robot.
- Section B's parts (#61, `BEntry`, `BExplore`, `BProve`) and the line's end onto Section B's floor with
  the drive onto the entry tile ([0037](architecture/decisions/0037-end-the-line-on-section-b-floor.md)):
  on the robot (2026-12-04) the line ended on the entry tile and the robot stopped on marker B. Section
  B's exploring and proof ran there on 2026-12-07. Not yet run there: the watch for the marker from the
  line on, the stop short of a wall, the two floor lengths (`LINE_FLOOR_BLACK_MM`, `LINE_FLOOR_LONG_MM`),
  what the seam at the ramp's top and the top of Section A's down-ramp read, and a line meeting the entry
  tile at an angle.

From Section A's proof (#62, [0032](architecture/decisions/0032-prove-section-a-and-stop-on-the-marker-tile.md)):
the stop on the marker's tile, the way out read from the sonar's three edges and `AExit` onto the
line ran on the robot in a full run from START to Section B (2026-12-04), where the map left nothing
to prove. Not yet run there: `AProve` with edges to look at, `AExit`'s way back to the marker, and the
map A save's LEDs (its time was 153-199 ms).

## Decided not to do

| Item | Reason | Revisit when |
|---|---|---|
| **R6 - spec defaults in every Params struct** | Changing `MotionControlParams` alone broke 15 tests: they start from a zero baseline on purpose, so unit tests do not depend on tuning. | A second mission needs its own parameters: then move `sectionAParams()` somewhere mission-agnostic. Do not change the defaults. |
| **D9 - merge `LineFollow::Mode` and `LineStatus`** | Not the same: `Mode::Ended` reports `Searching` while braking. | The line follower is reworked for Section B's entry line. |
| **D10 - natural order for `MissionPhase`** | The phase numbers in the serial log would change. | Section B adds phases anyway; `phaseOf()` in `MissionManager.h` is the one place to renumber. |
| **D12 - one setter in `motors.cpp`** | Register code the host cannot test; about 20 lines of gain. | The robot is available to check the motors. |

## Quality targets not met

From the refactoring plan's definition of done; none is a functional gap.

- `src/main.cpp` is 103 lines against 80, mostly comments.
- `CellExplorer.h` is about 580 lines and `MissionManager.h` about 400, against a goal of about 300. Helpers
  (`planNext`, the vote handling) can move to a second header with no behaviour change.
- Some inner state flags are still booleans in `CellExplorer` (`entered`, `decided`, `resumeNext`,
  `afterStop`, `braking`); they can become enums. Either change can be checked by comparing every tick of
  `test_section_a` and `test_run_loop` before and after, as in #51 and #52.
- A few functions in `include/` are not called by the firmware: those of D1, D2 and D3 above, and
  `odometryReset()` and `wallSteerReset()` (kept on purpose).
