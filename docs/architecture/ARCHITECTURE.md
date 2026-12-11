# Architecture

Current-state reference for the maze-solver firmware: what's actually decided and
built, not a plan for future work. This file is updated in place as the system
changes. For the reasoning behind a specific choice, see `decisions/`. For a
specific module's design, see `modules/` — created only once that module exists.

## Hardware abstraction: hybrid, not all-or-nothing

The competition rules require the provided Arduino Mega **board**, not any
particular software framework on it. We use the Arduino framework
(`framework = arduino`) for the toolchain, `setup()`/`loop()` glue, and
non-critical I/O — it gives us a working `Serial`, `Wire.h`, and vetted
libraries (e.g. MPU-6050 fusion) without reinventing them under deadline
pressure.

Timing-critical / performance-critical HAL modules (motor PWM, encoders,
ultrasonic timing, IR array ADC muxing) bypass the Arduino I/O primitives
entirely and access AVR registers directly (`DDRx`/`PORTx`/`TCCRn`/`ADMUX`/
`EICRA`/etc.) instead. `digitalWrite`/`digitalRead`/`analogRead` each cost
roughly 20-60x a direct register access, and a naive sequential `analogRead()`
sweep of the 8-channel IR array alone would burn a meaningful slice of a 10ms
control-loop tick.

Full reasoning, benchmarks, and the alternatives considered:
[`decisions/0001-hybrid-hardware-abstraction.md`](decisions/0001-hybrid-hardware-abstraction.md).

## Documentation structure

This directory is deliberately split by how often each piece changes:

- **`ARCHITECTURE.md`** (this file) — current-state facts, edited in place.
- **`decisions/`** — one immutable ADR per specific choice; superseded, never
  rewritten, so the reasoning trail survives a change of mind.
- **`modules/`** — one living doc per real module, added alongside that
  module's first working code, never ahead of it.

This project does not maintain a separate long-range roadmap document as a
source of truth. A detailed upfront plan (Big Design Up Front) drifts out of sync with
reality faster than it gets updated. We document what's real, when it becomes
real (Just Enough Design Up Front).

## Module layering

Three layers, enforced structurally — nothing in layer 2 or 3 may touch a
register or an Arduino I/O call directly:

1. **HAL** — one file pair per peripheral (`motors`, `encoders`, `ultrasonic`,
   `line_sensors`, `imu`, ...). Only layer allowed to touch hardware, per the
   hybrid policy above. `imu` is the one module that takes the framework
   exception rather than the register rule: it drives the MPU-6050 through
   `Wire.h`, and is also the only driver whose device can be absent, so both of
   its entry points return success/failure instead of a reading
   ([`decisions/0008`](decisions/0008-mpu6050-heading-and-tilt.md)).
2. **Control/algorithm layer** — works only through the HAL's function API
   and plain data. `lib/maze` and the pure-logic headers in `include/`
   (`core/`, `sense/`, `motion/`, `store/`, `mission/`, `panel/`) live here and must never include
   `Arduino.h` (see "Dual build target" below).
3. **Sequencing layer** — `src/main.cpp` and `RunLoop`
   (`include/mission/RunLoop.h`), the top-level run loop. Wires the other two
   layers together once per tick.

## Fixed-period control loop

`src/main.cpp`'s `loop()` runs `readSensors()` then `runAlgorithm()` once
every `CONTROL_LOOP_PERIOD_MS` (10ms / 100Hz — `include/spec/fixed/Hardware.h`). The
tick-due/drift-resync logic itself lives in `include/core/Scheduler.h`
(`tickDue()`), not inline in `main.cpp` — it's plain arithmetic with no
hardware dependency, so keeping it Arduino-free is what lets it run under
`env:native`'s test suite instead of only being checked by reading it.
`test/unit/test_scheduler/` covers the jitter, catch-up-resync, and
`millis()`-wraparound cases directly.

## Application glue

`src/app/` holds what `main.cpp` would otherwise carry: `heading_estimator` (the IMU, the gyro
bias captured at boot and the yaw integration), `telemetry` (the status line and the phase-change
line over serial) and `operator_io` (the pin side of the operator panel: the start button, the DIP
bank and the two LEDs; what the DIP means and what the LEDs show is the pure logic in `include/panel/`,
[panel](modules/panel.md)). It is non-critical glue
in the sense of ADR 0001, so it uses the Arduino framework (`Serial`, `pinMode`, `digitalRead`,
`digitalWrite`) rather than registers, and nothing in it is timing-critical. `eeprom_avr.h` is the
EEPROM through avr-libc's byte functions ([storage](modules/storage.md)). `main.cpp` keeps the driver
start-up order, `readSensors()`, `runAlgorithm()` and the tick, and when a map save is due cuts the
motors and writes it with the robot standing still.

## HAL modules

Register-level drivers live in `src/hal/` (not `lib/`). Code in `src/` is built
with `-Wextra`, `-Werror` and `-fno-exceptions` on top of the default `-Wall`,
so a warning fails the build; `env:mega` adds `-fno-rtti` and
`-Wstack-usage=128`. `lib/maze` opts into the same through its `library.json`; the flags are
not global because they would also hit the Arduino core. `lib/maze` is
header-only today, so nothing is compiled with those flags yet — a header is
built under the flags of whatever includes it. They take effect when the
library gains its first `.cpp`. The HAL access policy of ADR 0001 (registers only, no
`digitalWrite`/`analogRead`/`attachInterrupt` and the like) is checked
automatically; see the [testing guide](../testing.md).

Logic that needs no hardware (`Quadrature.h`, `MotorDrive.h`, `LineSense.h`,
`Heading.h` and the motion headers listed under "Control layer" below) stays in
`include/` so `env:native` can test it. A header there
with function bodies in it must appear in the coverage report or declare
`// coverage-exempt: <reason>`; see the [testing guide](../testing.md).

`include/` is grouped by layer and headers are included by path
(`#include "motion/Heading.h"`; [ADR 0012](decisions/0012-group-headers-by-layer.md)):
`core/` (`RobotState`, `Scheduler`, `MathUtil`), `sense/`, `motion/`, `store/` (the EEPROM layout,
below `mission/`), `mission/`, `panel/`, and `spec/` for the constants ([Spec layout](#spec-layout)).

Each HAL `.cpp` hand-maps registers to specific pins and `static_assert`s the
`spec/pins/PinMap.h` pin constants it depends on, so moving a pin without updating
the driver fails the build. The allocation is summarised under
[Hardware allocation](#hardware-allocation) below.

State shared between an ISR and the main loop is a `volatile` variable private
to its driver file, read through an accessor under `ATOMIC_BLOCK` (an AVR
load or store wider than a byte can be torn by an interrupt). This is checked
automatically, not left to review; see the [testing guide](../testing.md).

## Hardware allocation

Current state. Reasoning lives in
[`decisions/0002`](decisions/0002-drive-and-sensing-hardware-allocation.md) for
drive and sensing and
[`decisions/0007`](decisions/0007-non-blocking-ultrasonic-ranging.md) for the
ultrasonic echo path, with the pins moved to the PCB's by
[`decisions/0029`](decisions/0029-follow-the-pcb-for-the-pin-map.md); per-module detail is in [`modules/`](modules/).

### Ports

| Pins | Port bits | Owner |
|---|---|---|
| A0–A7 | `PF0`–`PF7` | IR array channels, read as one `PINF` |
| 36 | `PC1` | IR array emitter enable |
| 31 / 33 / 35 | `PC6` / `PC4` / `PC2` | ultrasonic triggers |
| A10 / A12 / A11 | `PK2` / `PK4` / `PK3` | ultrasonic echoes, front / left / right |
| A8 / A9 | `PK0` / `PK1` | unused (analog inputs) |
| 19 / 18 | `PD2` / `PD3` | left encoder A / B |
| 2 / 3 | `PE4` / `PE5` | right encoder A / B |
| 20 / 21 | — | I2C |

`PORTC` is shared between the ultrasonic triggers and the IR emitter enable, so
every write to it is read-modify-write; a plain assignment from one driver would
switch off the other's pin. `PORTF` must stay whole: the IR driver reads all
eight channels in a single `PINF`, and splitting them across ports loses that.

### Timers

| Timer | Owner |
|---|---|
| 0 | `millis()` — Arduino core |
| 1 | motors, right (`OC1A`/`OC1B`) |
| 2 | unused; 8-bit, so unusable as a 16-bit time base |
| 3 | free, but its outputs are pins 5/2/3 and 2/3 are the right encoder |
| 4 | motors, left (`OC4A`/`OC4B`) |
| 5 | ultrasonic time base — `TCNT5` only, no timer pin |

A 16-bit timer's temp register is per timer, so the motor timers are unaffected
by the ultrasonic driver. Any main-context access to `TCNT5`/`OCR5x`/`ICR5`
needs `ATOMIC_BLOCK`.

### Interrupts

All six external-interrupt pins are taken: `INT2`–`INT5` by the encoders,
`INT0`/`INT1` by I2C. Serial1 is unavailable as a result.

`PORTC` has no pin-change or external interrupt at all, which is why the echo
lines sit on `PORTK`. The three echoes share the `PCINT2` vector as
`PCINT18`–`PCINT20`, and `PCMSK2` admits only the sensor currently ranging —
which is what keeps `PK0`/`PK1` usable as analog inputs.

A future driver on A8/A9 (a battery sense, say) must not write `DIDR2` wholesale:
setting bits 2–4 (`ADC10`–`ADC12`) disables the digital input buffers on the
echo pins, and `PINK` then reads 0 for them.

### The shield PCB

A shield that plugs onto the Mega routes the panel, a reset button and every pin
([`hardware/shield/`](../../hardware/shield/README.md), designed, boards printed), but on the map
before [`decisions/0029`](decisions/0029-follow-the-pcb-for-the-pin-map.md). The robot is built on a
hand-routed board with the pins above, and that wiring is the reference: the printed shield is not
re-routed to match it, and a new shield revision would take those pins.
Reasoning: [`decisions/0023`](decisions/0023-shield-pcb-for-the-mega.md).

Power is split in two. `+5V` from the buck feeds the sensors, encoders and
motor-driver logic. The Mega's 5 V pins are on their own net, reached only through
switch SW4: ON to run on the battery, OFF before plugging in USB. 10 kΩ pull-downs
on D8 and D10 keep the motors off while the Mega is not driving them. Reasoning:
[`decisions/0024`](decisions/0024-the-mega-5v-on-its-own-switch.md).

## Driver/algorithm boundary — RobotState

`include/core/RobotState.h` is the only channel between hardware and logic.
Drivers (called from `readSensors()`) are the only code that writes it, once
per tick. Algorithm code (`runAlgorithm()`, and everything in `lib/maze`)
only reads it — never a pin, `analogRead`, `digitalWrite`, or `millis()`
directly.

This is what lets `lib/maze` compile and run its unit tests on a laptop
(`env:native`) with no robot attached: its input is a plain struct, not a
pin.

## Spec layout

`include/spec/` holds every constant, in four folders by why a value changes: `pins/`,
`measurements/` (arena and robot), `tuning/` and `fixed/` (rules and datasheets)
([ADR 0020](decisions/0020-group-the-spec-constants-by-why-they-change.md)). The headers are
Arduino-free, so the host builds and `lib/maze` can include them. How to use and update them, and the
provenance tags: [`include/spec/README.md`](../../include/spec/README.md).

## Control layer

Motion control, perception and the cell step are pure headers in `include/`, no `Arduino.h`, tested on
the host (the motion headers against a simulated plant, `test/support/sim.h`). `RunLoop` calls them
every tick from `main.cpp`, and the Section A run, line follower included, ran on the robot at the
mid-evaluation (tag `v0.1-section-a`), with a stored IR calibration that `main.cpp` loads at boot.
Per-module detail is in [`modules/`](modules/); the measured values are in `include/spec/measurements/`.

| Piece | File | Role |
|---|---|---|
| Odometry | `include/sense/Odometry.h` | encoder counts to distance and speed |
| Profile | `include/motion/MotionProfile.h` | trapezoid speed profile, stepped on a reference trajectory |
| Controller | `include/motion/MotionControl.h`, `include/motion/MotionTypes.h` | linear PID on the odometer + angular PID on the gyro, mixed into left and right duty |
| Moves | `include/motion/MotionPrimitives.h` | straight run along a held heading; in-place turn; a corner as a quarter-circle arc |
| Output | `include/motion/DriveCommand.h` | the `{left, right, enable}` handed to the motors |
| Perception | `include/sense/Perception.h` | once per tick, `RobotState` in and one derived `Perception` out: distance, speed, yaw rate, incline, the wall view, the line view, the floor class and the white run |
| Cell step | `include/mission/StepCell.h` | one move to the next cell centre that votes on the cell's three walls on the way, can carry on through the centre without stopping, places each tile's centre from where its side walls end and learns the tile size ([0027](decisions/0027-measure-tile-boundaries-from-the-side-walls.md)), anchors its stop on a wall ahead, and hands back the corridor's measured heading as a gyro correction; drives such a move back a tile at a time |
| Cell explorer | `include/mission/CellExplorer.h` | explores a maze cell by cell (sense, turn, step) through the cell step and `lib/maze`, generic in the maze size; reverses out of a dead end instead of turning round in it ([0025](decisions/0025-back-out-of-a-dead-end.md)); creeps clear of a wall a pivot jams on and turns again ([0028](decisions/0028-creep-clear-of-a-jammed-pivot.md)); the caller can ask it to stop on a tile or to drive to a chosen one over checked edges, first checking, for a map kept from an earlier run, that the robot stands where the map has it ([0036](decisions/0036-check-the-start-tile-against-a-kept-map.md)) |
| Marker exit | `include/mission/MarkerExit.h` | tells the approach marker; on its tile, stopped, reads the three edges for the way out (the one that heard nothing; no guess); later turns to it and drives over the gap to the line ([0032](decisions/0032-prove-section-a-and-stop-on-the-marker-tile.md)) |
| Mission manager | `include/mission/MissionManager.h`, `MissionParams.h`, `Parts.h`, `RunStart.h` | the run, part by part ([0016](decisions/0016-cut-the-run-into-parts.md)): starts it, runs the parts from a first to a last (the whole course, one part, or a stretch) and owns the one motion controller; no run ends on time ([0022](decisions/0022-no-run-ends-on-time.md)) |
| Kept run | `include/mission/KeptRun.h`, `MissionParams::kept` | the safe run and the fast run: the course driven from the start tile on the maps trial 1 kept, nothing explored; each drives the cheapest way by estimated time; the safe run checks the start and entry tiles against the map, looks for another way when a wall it finds leaves none, and saves a map it had to correct; the fast run does not write the walls it reads ([0038](decisions/0038-the-safe-run-verifies-and-the-fast-run-trusts.md)) and takes its corners as arcs ([0039](decisions/0039-corners-as-arcs-in-the-fast-run.md)), at a speed chosen from a ladder of levels and with no standing reads ([0044](decisions/0044-the-fast-run-climbs-in-levels-and-drops-the-stops-it-does-not-need.md)); the DIP bank selects it ([kept_run](modules/kept_run.md)) |
| Operator panel | `include/panel/PanelMode.h`, `PanelStart.h`, `PanelLeds.h` | what the DIP bank means, when the operator lets the run begin and what the two LEDs show, as pure functions; includes nothing from the mission ([0021](decisions/0021-operator-panel-built-apart-from-the-robot-logic.md)) |
| Run loop | `include/mission/RunLoop.h` | one tick of a run: perception, then the mission manager, then the map saves it made due; what the panel shows of the run; `src/main.cpp` applies it to the motors |
| Storage | `include/store/EepromPort.h`, `MapStore.h`, `include/mission/RunSave.h` | one EEPROM layout for the line calibration and both maps, each block with its own CRC-16, read back after it is written, map B in two slots; map A (with the marker's tile, the way out and the proved length) saved where Section A ends, which first unreadies both map B slots; map B at the first finish and after the proof; each with the robot standing still and the LEDs showing it ([0030](decisions/0030-one-eeprom-layout-for-the-calibration-and-the-maps.md), [0031](decisions/0031-map-a-keeps-the-markers-tile.md), [0032](decisions/0032-prove-section-a-and-stop-on-the-marker-tile.md)). Host-tested only |
| Line profile | `include/motion/LineProfile.h` | the line's heading every 60 mm, recorded by the explore and the safe run and saved with the maps; the fast run holds each stretch of the line to a speed its sharpness allows, turns into bends before the array sees them, and drives a sharp corner as one arc the array begins ([0045](decisions/0045-the-fast-run-drives-the-line-from-a-record-of-it.md), [line_profile](modules/line_profile.md)) |
| Run trace | `include/store/RunTrace.h` | the last run's time, speed, heading, phase and ultrasonic readings every 90 mm of odometer (the last 236 samples), written to the EEPROM as the run drives (a byte a tick, never waiting on the chip) and printed at the next boot, for a run made with no cable ([run_trace](modules/run_trace.md)) |
| Proof | `include/mission/Prove.h` | the proof that the best known route to a goal tile is the cheapest (its open search stays inside the places the maze can lie, [0034](decisions/0034-plan-on-where-the-maze-lies-not-on-a-copy.md)), by looking at the edges that could still shorten it: Section A's `AProve` and Section B's `BProve` run this one loop; keeps out of the start tile when told to ([0033](decisions/0033-aprove-is-the-proof-and-aexit-goes-back-to-the-marker.md)). Host-tested only |
| Section B | `include/mission/SectionB.h`, `FinishSource.h` | Section B's maze: begins the 17x17 map on the entry tile, explores until the finish is told (by default the robot's detector: 80 mm of white in a row under the IR array, [0026](decisions/0026-finish-on-a-long-white-run.md)), then looks at the edges that could still shorten the path until it is proved (by estimated time, [0035](decisions/0035-cost-the-route-by-estimated-time.md)) or the next one is out of reach. Host-tested; the finish tile's readings are from the robot |
| Wall sensing | `include/sense/WallSense.h`, `WallEdge.h` | ultrasonic readings to "wall or open" per side, a heading trim that centres the robot, and where a side wall ends or begins along the path |
| Incline | `include/sense/Tilt.h` | nose-up slope in accelerometer counts from the forward axis, and a level capture that nothing calls yet (the bench level is used) |
| Line view | `include/sense/LineView.h` | one sweep of the IR array to where the line is |
| Line follower | `include/motion/LineFollow.h` | steers on the line view's centroid as a heading offset; searches for a lost line toward the side it was last seen; does not take an all-white view on the ramp for a lost line; ends where the board meets Section B's floor ([0037](decisions/0037-end-the-line-on-section-b-floor.md)) or at both side walls ([0042](decisions/0042-end-the-line-and-the-entry-by-the-side-walls.md)); runs at 450 mm/s with the speed held ([0041](decisions/0041-run-the-line-at-450-mm-s-with-the-speed-held.md)) |
| Bridge entry | `include/mission/BridgeEntry.h` | from the line's end on, square to the maze and centred between the walls, stopping on marker B's centre when the floor pattern tells it (marker A's detector, watched from the line on; no distance from the board's end assumed; without it, where the side walls put the centre ([0042](decisions/0042-end-the-line-and-the-entry-by-the-side-walls.md)); with neither, `NoMarker`); Section B's map begins there; the fast run rolls on over the marker into Section B where its route goes straight on ([0045](decisions/0045-the-fast-run-drives-the-line-from-a-record-of-it.md)) |
| Floor pattern | `include/sense/FloorPattern.h` | the IR array's floor class (black, white, air, mixed) along the path: the approach marker and the gap before the ramp; and how long one class under the array has lasted (`FloorRun`): white tells Section B's finish, black the line's end |

## Dual build target

`platformio.ini` defines five environments, all extending `[common]`
(`-std=gnu++17`, `-Wall`, `-Wextra`, `-Werror`, `-fno-exceptions`) so none
drifts out of parity
with the others:

- `env:mega` — the real robot. The platform and its framework and toolchain
  packages are pinned to exact versions.
- `env:native` — host-PC build for `lib/maze` and the pure-logic headers in
  `include/`, which must never include `Arduino.h`.
- `env:native_san`, `env:native_cov` — the same host tests built with
  sanitizers, and with coverage instrumentation. What they are for is in the
  [testing guide](../testing.md).
- `env:bench` — the bench firmware: `env:mega` with `src/main.cpp` swapped for
  [`tools/bench/`](../../tools/bench/README.md), a serial console that drives the same drivers,
  perception, motion controller and IR calibration to check the robot and
  measure it. Not the mission; CI builds it so it keeps compiling.

## Continuous integration

`.github/workflows/ci.yml` runs on every pull request and every push to `main`:
`lint` and `static-checks` first, then `native` and `avr-build` in parallel,
then `CI gate`. The gate is the one required status check; it always reports, so
a docs-only change passes without running the heavy jobs. Beside it, and not part
of it, an advisory `report` job comments the firmware size change and the open
`<<TBD>>` placeholders on each PR. `pr-title.yml` (the PR title check) and
`nightly.yml` (slow extras) are separate workflows because their triggers
differ. What each check does, how to run it locally and what to do when it
fails is in the [testing guide](../testing.md).

---

*More sections land here as they're established by the PRs that build them —
this file intentionally does not yet describe work still in flight.*
