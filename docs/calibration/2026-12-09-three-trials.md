# The three trials in a row (2026-12-09)

A rehearsal of competition day: trial 1 (explore), trial 2 (safe run) and trial 3 (fast run), one
after the other on the hand-built course, from the same start tile and direction. The robot had
the commits of this branch, with `KEPT_FAST_LEVEL = 6` in `include/spec/tuning/KeptRun.h`.

The raw logs are the robot's EEPROM trace, read over USB after each run:

- [`raw/2026-12-09-trial1.log`](raw/2026-12-09-trial1.log)
- [`raw/2026-12-09-trial2.log`](raw/2026-12-09-trial2.log)
- [`raw/2026-12-09-trial3.log`](raw/2026-12-09-trial3.log)

Each `trace,` row is `t_ms, dist_mm, phase, fault, moves, speed, heading, usF, usL, usR`. Phases:
1 Sense, 2 Turn, 3 Step, 4 Done, 5 Fault, 6 Approach / B entry, 7 Line. The `line:` row is the
saved line profile, one heading every 60 mm in 2-degree units. The lines `no gyro, will not start`
and `phase 5 fault 1` after them come from booting on USB power to read the log, not from the run.

## Results

| | Trial 1, explore | Trial 2, safe | Trial 3, fast |
|---|---|---|---|
| Time | (trace full at 68.5 s) | 62.0 s | **19.68 s** |
| Faults | none | none | none |
| Section A | 63.4 s, to the approach | 14.7 s | 4.1 s |
| Line | from 64.6 s | 16.2-24.2 s (8.0 s) | 4.4-10.4 s (6.0 s) |
| Section B | not in the trace | 25.1-62.0 s | 11.0-19.7 s (8.7 s) |

- **Trial 1** saved fresh maps of both sections and the line. The trace holds 236 samples, so it ends
  on the line; the line's sharp corner was found at 2122 mm, turning -86 degrees.
- **Trial 2** drove the kept route and saved the line again.
- **Trial 3** read the maps and the line from EEPROM and finished in 19.68 s, the best run so far
  (the day began at 21.94 s). Nearest side wall in Section B: about 100 mm.

Not measured: runs at other battery levels, and other start tiles or directions.
