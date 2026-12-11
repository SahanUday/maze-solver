# maze-solver
Arduino Mega robot that autonomously explores and shortest-path solves a two-section maze connected by a line-followed bridge.

## Development setup

```
pip install -r requirements-dev.txt
pre-commit install
```

Firmware builds/uploads are handled by the PlatformIO VS Code extension - no separate PlatformIO install needed for that.

## Choosing which parts the robot runs

The run is cut into parts (`AExplore`, `AProve`, `AExit`, `Line`, `BEntry`, `BExplore`, `BProve`;
[ADR 0016](docs/architecture/decisions/0016-cut-the-run-into-parts.md)). The firmware runs the stretch
set by `RUN_PART_FIRST` and `RUN_PART_LAST` in [include/spec/tuning/Run.h](include/spec/tuning/Run.h). The
competition setting is the whole course (`AExplore` to `BProve`). To test one part on the robot, edit the
two constants, flash, and place the robot where the first part expects it:

| FIRST | LAST | What runs | Put the robot |
|---|---|---|---|
| `AExplore` | `BProve` | The whole course (the competition setting). Today it runs `AExplore`, `AProve`, `AExit`, `Line` and stays in `Line`: the line has no end rule yet (#60), so the Section B parts are never reached. | On the Section A start tile |
| `AExplore` | `Line` | Section A, out to the line, then the line | On the Section A start tile |
| `AExplore` | `AExit` | Section A (explore to the marker, prove the path), back to the marker, out to the line, then stop | On the Section A start tile |
| `AExplore` | `AProve` | Section A and its proof, then stop where the proof ended | On the Section A start tile |
| `AExplore` | `AExplore` | Explore until the marker, stop on its tile and read the way out | On the Section A start tile |
| `Line` | `Line` | Follow the line (no end rule yet, #60) | On the line, past the gap |
| `Line` | `BProve` | The same today. Later it will be the line plus Section B | On the line, past the gap |
| `BEntry` | `BProve` | Section B alone: explore from the entry tile until it stops on the white finish tile, then prove the path. Needs a line calibration (the finish is seen by the IR array) | On the Section B entry tile, facing in, the bridge's opening behind |

Refused selections:

- `AProve`, `AExit` or `BProve` as the first part, because they carry on a map and can't start alone.
- A last part before the first, which fails to compile.
- Without a line calibration, the run ends after `AExplore` whatever the last part is, and a run that starts at `Line` or a Section B part is refused.

## Bench firmware: check and measure the robot

[tools/bench](tools/bench/README.md) is a separate firmware that checks every sensor and motor,
calibrates the line sensor and takes the measurements the constants in `include/spec/` need. It is
not the program the robot competes with.

## Hardware: the Mega shield

The modules and the operator panel connect through a shield PCB, designed in KiCad 10:
[hardware/shield](hardware/shield/README.md) has the pinout, the power rules, the parts list and the
factory files.

## Hardware: the Mega shield

The modules, the operator panel and the Mega's 5 V switch connect through a shield PCB, designed in
KiCad 10: [hardware/shield](hardware/shield/README.md) has the pinout, the power rules (turn **MEGA 5V
off before plugging in USB**), the parts list and the factory files.

## Testing and checks

Commits are checked automatically by pre-commit, and every pull request runs the
full set in CI. What each check is, how to run it yourself, and what to do when
one fails: [docs/testing.md](docs/testing.md).
