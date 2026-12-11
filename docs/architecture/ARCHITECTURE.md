# Architecture

How the maze-solver firmware is put together. The [README](../../README.md) describes the robot and how to
run it; each module has its own page in [modules/](modules/).

## The course

```mermaid
flowchart LR
    S["START tile"] --> A["Section A<br/>4 x 4 maze"] --> M["Marker tile"]
    M --> G["Black strip<br/>and gap"] --> L["Bridge<br/>black line"] --> E["Entry tile<br/>marker"]
    E --> B["Section B<br/>9 x 9 maze"] --> F["FINISH<br/>white tile"]
```

## Layers

The logic never touches hardware, so it builds and is tested on a PC.

```mermaid
flowchart TB
    subgraph robot["Robot only (src/)"]
        main["main.cpp<br/>100 Hz loop"]
        hal["hal/<br/>register-level drivers"]
        app["app/<br/>serial, IMU heading, panel pins, EEPROM"]
    end
    subgraph logic["Pure logic, no Arduino.h (include/, lib/maze/)"]
        mission["mission/<br/>the run"]
        motion["motion/<br/>moving"]
        sense["sense/<br/>reading the world"]
        store["store/<br/>EEPROM layout"]
        panel["panel/<br/>buttons and LEDs"]
        maze["lib/maze<br/>map, planning, proof"]
    end
    main --> hal
    main --> app
    main --> mission
    main --> panel
    mission --> motion
    mission --> sense
    mission --> store
    mission --> maze
    motion --> sense
```

| Rule | Where |
|---|---|
| Only `src/hal/` and `src/app/` touch pins and peripherals | |
| Pure-logic headers never include `Arduino.h` | `include/`, `lib/maze/` |
| Drivers write one struct, logic only reads it | [RobotState.h](../../include/core/RobotState.h) |
| Every constant lives in one place, grouped by why it changes | [include/spec/](../../include/spec/README.md) |
| No heap; a warning fails the build; stack use per function is capped on the Mega | [platformio.ini](../../platformio.ini) |
| State shared with an interrupt is `volatile`, private to its driver, read under `ATOMIC_BLOCK` | `src/hal/` |

## One control tick

[main.cpp](../../src/main.cpp) does this every 10 ms (`CONTROL_LOOP_PERIOD_MS`):

```mermaid
flowchart LR
    hal["Drivers and<br/>IMU heading"] -->|RobotState| per["Perception<br/>distance, walls, line, floor"]
    per --> mm["Mission manager<br/>which part, what next"]
    mm -->|MotionTarget| mc["Motion control<br/>PID on distance and heading"]
    mc -->|DriveCommand| mot["Motors"]
    mm -.heading fix.-> hal
    mm -.map save due.-> ee["EEPROM<br/>motors cut first"]
```

## The run

The course is cut into seven parts. Each ends on something the robot senses, never on a clock.

```mermaid
flowchart TB
    AE["AExplore<br/>explore Section A"] -->|"marker seen, way out read"| AP["AProve<br/>prove the path"]
    AP -->|"no edge can shorten it"| AX["AExit<br/>back to the marker, out over the gap"]
    AX -->|"line seen"| LN["Line<br/>cross the bridge"]
    LN -->|"board ends or walls on both sides"| BN["BEntry<br/>onto the entry tile"]
    BN -->|"entry tile centre"| BE["BExplore<br/>explore Section B"]
    BE -->|"long run of white"| BP["BProve<br/>prove the path"]
    BP --> D["Done"]
```

The DIP switch picks one of three runs. Maps and the line's shape stay in the EEPROM between runs.

| Run | Parts | Maps |
|---|---|---|
| Explore | all seven | built from nothing, proved, saved |
| Safe | `AExit` to `BExplore` | driven, checked against the walls and corrected |
| Fast | `AExit` to `BExplore` | driven and trusted, with higher speeds and arc corners |

## Modules

Look here before adding a function or type.

### Mission: `include/mission/`

| Module | Does |
|---|---|
| [run_loop](modules/run_loop.md) | one tick of a run, from sensors to drive command |
| [mission_manager](modules/mission_manager.md) | runs the parts in order and owns the motion controller |
| [cell_explorer](modules/cell_explorer.md) | explores or drives a maze tile by tile |
| [step_cell](modules/step_cell.md) | one move to the next tile centre, reading its walls on the way |
| [marker_exit](modules/marker_exit.md) | finds the way out of Section A and drives it |
| [bridge_entry](modules/bridge_entry.md) | from the end of the line onto Section B's entry tile |
| [section_b](modules/section_b.md) | Section B: explore to the finish, then prove |
| [prove](modules/prove.md) | looks at the edges that could still shorten the path |
| [kept_run](modules/kept_run.md) | the safe and fast runs |

### Maze: `lib/maze/`

| Module | Does |
|---|---|
| [maze](modules/maze.md) | map, flood-fill planning, route cost, shortest-path proof |

### Motion: `include/motion/`

| Module | Does |
|---|---|
| [motion_control](modules/motion_control.md) | PID on distance and heading, motor feedforward |
| [motion_profile](modules/motion_profile.md) | trapezoid speed profile |
| [motion_primitives](modules/motion_primitives.md) | straight, pivot turn, arc corner |
| [line_follow](modules/line_follow.md) | follows the bridge line |
| [line_profile](modules/line_profile.md) | records the line's shape so the fast run can look ahead |
| [heading](modules/heading.md) | gyro bias and heading integration |

### Sensing: `include/sense/`

| Module | Does |
|---|---|
| [perception](modules/perception.md) | builds the per-tick view from `RobotState` |
| [wall_sense](modules/wall_sense.md) | wall or open, centring, side-wall edges |
| [floor_pattern](modules/floor_pattern.md) | marker, gap and finish from the IR array |
| [line_sense](modules/line_sense.md) | IR calibration and black mask |
| [line_view](modules/line_view.md) | where the line is under the array |
| [odometry](modules/odometry.md) | encoder counts to distance and speed |

### Core: `include/core/`

| Header | Holds |
|---|---|
| [RobotState.h](../../include/core/RobotState.h) | what the drivers hand to the logic each tick |
| [Scheduler.h](../../include/core/Scheduler.h) | `tickDue`, the fixed-period tick |
| [MathUtil.h](../../include/core/MathUtil.h) | `absf`, `clampSymmetric`, saturating add |

### Drivers and I/O: `src/`

| Module | Does |
|---|---|
| [motors](modules/motors.md) | 20 kHz PWM to the two H-bridges |
| [encoders](modules/encoders.md) | 4x quadrature counting in interrupts |
| [ultrasonic](modules/ultrasonic.md) | three wall sensors, never blocking |
| [line_sensors](modules/line_sensors.md) | 8-channel IR array on the ADC |
| [imu](modules/imu.md) | MPU-6050 gyro and accelerometer |
| [operator_io](modules/operator_io.md) | start button, DIP switch, LEDs |

### Operator panel and storage

| Module | Does |
|---|---|
| [panel](modules/panel.md) | what the switches mean, when a run starts, what the LEDs show |
| [storage](modules/storage.md) | EEPROM layout for calibration, maps and line |
| [run_trace](modules/run_trace.md) | records a run in the EEPROM for reading back later |

## Hardware access

The rules require the Arduino Mega board, not the Arduino framework. We use both styles:

- **Registers** for everything timing-critical: motors, encoders, ultrasonic, IR array. The Arduino calls are
  roughly 20-60 times slower than a register access, and eight `analogRead()` calls alone would take about
  8 % of the 10 ms tick.
- **Arduino framework** for the rest: `Serial`, `Wire` (IMU), panel pins, boot-time reads. Nothing there is
  time-critical.

## Hardware allocation

[PinMap.h](../../include/spec/pins/PinMap.h) is the reference for every pin; it follows the robot's
hand-routed board. Each driver `static_assert`s the pins it maps to registers, so moving a pin without
updating its driver fails the build.

| Pins | Port | Used by |
|---|---|---|
| A0-A7 | `PF0`-`PF7` | IR array |
| 36 | `PC1` | IR emitters |
| 31 / 33 / 35 | `PC6` / `PC4` / `PC2` | ultrasonic triggers, front / left / right |
| A10 / A12 / A11 | `PK2` / `PK4` / `PK3` | ultrasonic echoes, front / left / right |
| 19 / 18 | `PD2` / `PD3` | left encoder |
| 2 / 3 | `PE4` / `PE5` | right encoder |
| 6 / 7 / 8 | `PH3`-`PH5` | left motor: forward, reverse, enable |
| 11 / 12 / 10 | `PB5` / `PB6` / `PB4` | right motor: forward, reverse, enable |
| 20 / 21 | `PD1` / `PD0` | I2C to the IMU |
| 38, 40-46 (even), 22, 24 | | start button, DIP switch, LEDs |

| Timer | Used by |
|---|---|
| 0 | `millis()` |
| 1 | right motor PWM |
| 4 | left motor PWM |
| 5 | ultrasonic echo timing |
| 2, 3 | free (never drive Timer 3's outputs: pins 2 and 3 are the right encoder) |

| Interrupts | Used by |
|---|---|
| `INT2`-`INT5` | encoders, on `Serial1`'s pins and two others |
| `INT0`, `INT1` | their pins carry I2C |
| `PCINT2` | ultrasonic echoes (`PORTC`, where the triggers are, has no pin interrupts) |

Two shared resources to respect:

- `PORTC` holds the ultrasonic triggers and the IR emitter enable: always read-modify-write it.
- Setting `DIDR2` as a whole byte would switch off the echo inputs on `PORTK`.

### Power and the shield

The power system is in [power_system_design.md](../power_system_design.md).

[hardware/shield](../../hardware/shield/README.md) is a shield PCB designed for an earlier pin map, with the
Mega's 5 V on its own switch and pull-downs on the motor enables. The robot itself runs on the hand-routed board.

## Build and test

| Environment | Builds |
|---|---|
| `mega` | the competition firmware |
| `bench` | the same drivers with a serial test console instead of the mission ([tools/bench](../../tools/bench/README.md)) |
| `native` | the unit tests on a PC |
| `native_san` | the same tests with AddressSanitizer and UBSan |

CI runs the format check, both firmware builds and both test environments on every pull request. How the
tests are written: [test/README.md](../../test/README.md).
