# Bench firmware

A separate firmware that checks every sensor and motor and takes the measurements the constants in
[`include/spec/`](../../include/spec/) need. **It is not the program the robot competes with.** It runs
the mission's own drivers, perception, motion controller and IR calibration, so what it reads is what
the mission sees.

## Run it

```
pio run -e bench -t upload        # then the serial monitor at 250000 baud, and type h
pio run -e mega -t upload         # put the mission back afterwards
```

Keep the robot still for the first two seconds (the gyro is zeroed).

## Safety

**The motors never move on their own:** only `o`, `s`, `sf`, `t` and `a` start them, and any key stops
them. Lift the wheels off the floor for the first `o` and `s`.

These limits hold whatever the controller does (they are set in [`bench.h`](bench.h)):

| Limit | Value |
|---|---|
| Open-loop run (`o`) | 3 s |
| Closed-loop move (`s`, `t`, `a`) | 20 s |
| Distance from where the move began | 2100 mm |
| Wall ahead while driving forward | stop at 130 mm |
| Open loop pushing at duty 250 or more with neither wheel turning | stop after 600 ms |

## Commands

| Command | What it does |
|---|---|
| `w` | every sensor once, and the slowest tick since the last `w` |
| `v [ms]` | stream that line every `ms` (default 100, down to 10) until any key |
| `z` | zero the odometer and encoder counts (push the robot along a tape, then `w`) |
| `b` | zero the gyro again (hold still) |
| `m [ms] [label]` | hold still and measure: mean, sd, min, max of each IR channel, ultrasonic, the incline and the gyro, plus the heading drift |
| `k`, `f`, `save`, `cal` | IR calibration, see below |
| `ck`, `cc` | start check: keep this tile's walls, then read again and compare |
| `o <L> <R> <ms>` | open loop: a fixed signed duty on each wheel (up to 799); prints the counts and speed per wheel |
| `s <mm> [mm/s]` | closed-loop straight with the mission's controller; prints the time and the error |
| `sf <mm> [mm/s]` | as `s`, with the fast run's plan and feedforward |
| `t <deg>` | closed-loop turn in place, CCW positive |
| `a <mm/s> <r mm> <deg> [tiles] [ff\|d] [mvwc]` | a corner as the fast run takes it; `h` explains the options |
| `rq [share]`, `la [ms]` | the arc's turn-rate ramp share and look-ahead |
| `use e\|s\|f` | `s` and `t` run with the explore's, safe run's or fast run's plan and gains |
| `g [kpT kdT kiH [kpD kiD]]` | set the gains in use until reset; no numbers prints them |
| `p`, `h`, `x` | settings, help, stop |

## Calibrate the line sensor

The mission only reads a calibration; this is where one is made. It is kept in EEPROM, so it stays
after the mission is uploaded again.

1. Upload the bench firmware and open the serial monitor.
2. `k`, then slide every IR channel over both white and black.
3. `f`. Check that the table ends with `looks real ... yes`.
4. `save`. Wait for `saved and read back OK`.
5. Upload the mission (`pio run -e mega -t upload`).

Do this before the trials: the rules forbid re-programming the robot during them.

## Reading the output

Lines starting with `#` are for people. Every other line is CSV whose first field says what it is
(`status`, `stat`, `open`, `move`, `result`, `cal` and so on), so a saved log can be split with `grep`.

## Files

Every 10 ms [`main.cpp`](main.cpp) reads the sensors, runs the mission's perception and gives one tick
to the command that is running.

| File | Responsibility | Commands |
|---|---|---|
| `main.cpp` | setup, loop, shared state, starting and stopping the active command | |
| `console.cpp` | collects a typed line and calls the command it names | `z`, `b`, `x` |
| `help.cpp` | the command list and the settings in use | `h`, `p` |
| `status.cpp` | reads every sensor and prints it | `w`, `v` |
| `measure.cpp` | statistics while standing still | `m` |
| `line_calibration.cpp` | IR calibration and its EEPROM copy | `k`, `f`, `save`, `cal` |
| `start_check.cpp` | the mission's start-tile check | `ck`, `cc` |
| `drive.cpp` | the only place that writes the motors | |
| `open_loop.cpp` | fixed duty on each wheel | `o` |
| `moves.cpp` | closed-loop straights and turns, and their gains | `s`, `sf`, `t`, `use`, `g` |
| `arc.cpp` | a fast-run corner | `a`, `rq`, `la` |
| `bench.h` | safety limits, shared state, helpers (`helpers.cpp`) | |
| `commands.h` | the functions the files call in each other | |

To add a command: write it in the file it belongs to, declare it in `commands.h`, call it from
`runCommand()` in `console.cpp`, and list it in `help.cpp` and here.
