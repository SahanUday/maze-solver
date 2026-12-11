# maze-solver

An Arduino Mega 2560 robot that explores a two-section maze, then drives it again by the best way it
found. Built for the EE4360 maze solver competition at the University of Moratuwa
([rules](docs/Maze_Solver.pdf)).

The course is Section A (a 4 x 4 maze), a bridge crossed by following a line, and Section B (a 9 x 9 maze).

## The robot

![The robot, from the front and above (CAD)](hardware/cad/top.png)

| Part | Used for |
|---|---|
| Arduino Mega 2560 | the controller; sensors and motors are driven through AVR registers |
| 2 x JGA25-370 motors with encoders, 2 x IBT-2 (BTS7960) drivers | driving and odometry |
| 3 x HC-SR04 ultrasonic sensors | walls: front, left, right |
| 8-channel analog IR array | the line, the markers and the finish |
| MPU-6050 | heading and tilt |
| Start button, 4-way DIP switch, 2 LEDs | choosing a run and showing what the robot is doing |

## The three runs

The DIP switch picks the run before the start button is pressed, so nothing is reprogrammed between trials.

| DIP: RUN, FAST | Run | What it does | Blinks while waiting |
|---|---|---|---|
| off, any | Explore | Explores both sections with flood-fill, proves the quickest path in each (by estimated time) and saves the maps to EEPROM | 1 |
| on, off | Safe | Drives the saved maps, checking the walls on the way and correcting the map | 2 |
| on, on | Fast | Drives the saved maps without changing them: higher speeds and arc corners | 3 |

The other two switches (CAL, reserved) stay off. A safe or fast run is refused until an explore run has
saved the maps. Details: [panel](docs/architecture/modules/panel.md) and
[kept runs](docs/architecture/modules/kept_run.md).

## How the code is organised

| Folder | Holds |
|---|---|
| [src/](src/) | `main.cpp` (a 100 Hz control loop), `hal/` register-level drivers, `app/` serial, IMU and panel glue |
| [include/](include/) | the robot's logic, by layer: `sense/`, `motion/`, `mission/`, `store/`, `panel/`, `core/` |
| [include/spec/](include/spec/README.md) | every constant: pins, measurements, tuning, fixed limits |
| [lib/maze/](lib/maze/) | the map, flood-fill, route cost and path proof |
| [tools/bench/](tools/bench/README.md) | a second firmware for checking and calibrating the robot |
| [test/](test/README.md) | unit tests that run on a PC |
| [hardware/](hardware/README.md) | the parts, the power system, the CAD views, the robot's board and a shield PCB design |

The logic never touches hardware, so it is tested on a PC. The design, with diagrams, is in
[ARCHITECTURE.md](docs/architecture/ARCHITECTURE.md), with one page per module in
[docs/architecture/modules/](docs/architecture/modules/). The power system is in
[hardware/power.md](hardware/power.md).

## Build, upload and test

With [PlatformIO](https://platformio.org/) (the VS Code extension includes it):

```
pio run -e mega -t upload       # the competition firmware
pio device monitor -b 250000    # the robot's serial log
pio test -e native              # unit tests, no robot needed
```

## Choosing which parts the robot runs

The run is cut into parts (`AExplore`, `AProve`, `AExit`, `Line`, `BEntry`, `BExplore`, `BProve`; see
[the mission manager](docs/architecture/modules/mission_manager.md)). The firmware runs the stretch
set by `RUN_PART_FIRST` and `RUN_PART_LAST` in [include/spec/tuning/Run.h](include/spec/tuning/Run.h). The
competition setting is the whole course (`AExplore` to `BProve`). To test one part on the robot, edit the
two constants, flash, and place the robot where the first part expects it:

| FIRST | LAST | What runs | Put the robot |
|---|---|---|---|
| `AExplore` | `BProve` | The whole course (the competition setting) | On the Section A start tile |
| `AExplore` | `Line` | Section A, out to the line, then the line to its end on Section B's floor | On the Section A start tile |
| `AExplore` | `AExit` | Section A (explore to the marker, prove the path), back to the marker, out to the line, then stop | On the Section A start tile |
| `AExplore` | `AProve` | Section A and its proof, then stop where the proof ended | On the Section A start tile |
| `AExplore` | `AExplore` | Explore until the marker, stop on its tile and read the way out | On the Section A start tile |
| `Line` | `Line` | Follow the line to its end on Section B's floor | On the line, past the gap |
| `Line` | `BProve` | The line, onto the entry tile, then Section B | On the line, past the gap |
| `BEntry` | `BProve` | Section B alone: explore from the entry tile until it stops on the white finish tile, then prove the path. Needs a line calibration (the finish is seen by the IR array) | On the Section B entry tile, facing in, the bridge's opening behind |

Refused selections:

- `AProve`, `AExit` or `BProve` as the first part, because they carry on a map and can't start alone.
- A last part before the first, which fails to compile.
- Without a line calibration, the run ends after `AExplore` whatever the last part is, and a run that starts at `Line` or a Section B part is refused.

## Bench firmware: check and measure the robot

[tools/bench](tools/bench/README.md) is a separate firmware that checks every sensor and motor,
calibrates the line sensor and takes the measurements the constants in `include/spec/` need. It is
not the program the robot competes with.

## Wiring

The robot is wired on a hand-routed board, and [PinMap.h](include/spec/pins/PinMap.h) is the reference
for it ([hardware/board](hardware/board/README.md)). [hardware/shield](hardware/shield/README.md) is a
shield PCB designed in KiCad 10 for an earlier pin map; its README lists the signals that differ.

## Checks

In the GitHub repository, CI checks the formatting, builds both firmwares and runs the unit tests on every
pull request. How the tests are written: [test/README.md](test/README.md).

## Team

- Sahan Udayanga
- Gaya Ravindu Ranaweera
- Ravimal Ranathunga

## License

[MIT](LICENSE)
