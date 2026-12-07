# run_loop

One control tick of a run: sensors in, drive command out. Pure logic in
`include/mission/RunLoop.h`, tested by `test/integration/test_run_loop/`; `src/main.cpp` is the thin shell that reads the
hardware and applies the result.

## Interface

- `RunLoop` - the perceiver, the latest `Perception`, the mission manager
  ([mission_manager](mission_manager.md)) and its parameters.
- `runLoopInit(rl, imuPresent, lineCal, parts)` - a run not yet started. `lineCal` is the IR array's
  calibration or null. Without a usable channel the run is `wallsOnly`; without a gyro it is failed
  (`NoImu`). `parts` is which parts of the course to run (all of them by default).
- `runLoopTick(rl, state, go, headingFixDeg)` - one tick; returns the
  `DriveCommand`. `headingFixDeg` is what to subtract from the gyro heading. `go` is the operator's
  start, from the panel's `PanelStart` ([panel](panel.md)).
- `runLoopSelect(rl, mode)`, `runLoopPanelMode(rl, mode)` - set the run up for the panel's mode while it waits
  to start: explore, or the safe or fast run on the maps kept in the EEPROM ([kept_run](kept_run.md)). A speed
  run with no usable maps (or no line calibration) is refused: `runLoopPanelMode` gives the panel `Refused`.
  Done once per setting; the mission is reset only while it waits. The setting also says what the run may
  write: explore arms the saves (`runSaveArm`), the safe run saves what it corrected (`runSaveWriteBack`).
- `runLoopSetStore(rl, port, status)` - the EEPROM the run saves its maps to and what it held at boot;
  without it nothing is saved.
- `runLoopSaveDue(rl)`, `runLoopSave(rl)` - a map save is due after the tick; the caller stops the
  robot and cuts the motors, then `runLoopSave()` writes it and waits for the EEPROM
  ([storage](storage.md)).
- `runLoopPanelRun(rl, counting)` - the run as the panel shows it: a run whose last map save did not
  read back shows as ended badly.

## How it works

1. `RobotState` goes through `perceive()`.
2. The mission manager takes the tick: it starts the run when told `go` and steps the parts.
   `setup()` has zeroed the gyro with the robot held still by then.
3. The mission's heading correction is handed back for the caller to apply.
4. `runSaveTick()` notes a map save the tick has made due ([storage](storage.md)).

`main.cpp` applies the command: `motorsEnable()` when `enable` changes, `motorSet()` for both
wheels, and the heading fix through the heading estimator (`src/app/heading_estimator.*`). The
serial lines come from `src/app/telemetry.*`; the DIP bank and the LEDs, which show the mission's
stage, from `src/app/operator_io.*` and the panel ([panel](panel.md)). When a save is due it cuts the
motors instead and writes it before the next tick: the robot is standing still.

## Invariants

- `RobotState` is copied, never written.
- A command with `enable` false leaves the drivers coasting: before the start, no gyro, a fault.
- The motors are touched only through the command this returns.

## Status

Host tests, including a whole run from power-on to the marker and onto the line through the raw sensors in the
simulated arena. Ran on the robot at the mid-evaluation (tag `v0.1-section-a`). `main.cpp` loads the
stored IR calibration at boot ([line_sense](line_sense.md)) and passes it; without a usable one the
run is walls only: it explores every reachable tile and stops (`Done`).

## Status line

While the run is going, `src/app/telemetry.cpp` prints one CSV line every `RUN_LOG_EVERY_MS` (200 ms; 0 =
off) after a `# status ...` header: time, phase, fault, moves, turns, flags (1 marker seen, 2 gap
seen, 4 turning to the exit), odometer, speed, heading, the three ultrasonics (0 = no echo), the IR
floor class (0 black, 1 white, 2 air, 3 mixed), the line error, the eight raw IR counts, the drive duty
and Section B's `looks` (edges looked at for the proof) and `proved` (the path's length in tiles, 0
until proved). Moves and turns are those of the explorer of the part running, so Section B's in its
parts. Integers only. A phase change also prints
`run: phase N fault F moves M turns T part P looks L proved R`.

So that a run's map can be checked against the maze afterwards, each section's map is printed once, as
`map A side 7 pos P heading H cells <hex> visited <hex>`: a byte per cell (low nibble the walls N E S W,
high nibble the edges looked at), row by row from the map's north, then a bit per visited cell, lowest
bit first. Section A's is printed when the run goes past its proof or stops in Section A, only in a run
that began there; Section B's when the run stops in it (map `B`, side 17).
