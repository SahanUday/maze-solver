# Exploring at 200 mm/s (2026-12-07)

The values are in `include/spec/tuning/Motion.h`: cruise 200 mm/s, turns at 150 deg/s over a
600 deg/s^2 ramp, acceleration 500 mm/s^2. Before: 150 mm/s, 120 deg/s, 400 deg/s^2.

## On the robot

One run of the whole course from START, as reported in PR #114. The raw log is not in the repo, and
the run was made before the last changes of PRs #111 and #113 were merged in.

| Measured | Value |
|---|---|
| Section A | 54 s |
| Line | 15 s |
| Section B, explored and proved | 287 s |
| Section B map | 64 tiles, 143 edges, consistent with the maze |
| Turns | 1.0-1.6 s |
| Front stops | 120-135 mm |
| Highest duty | 424 exploring, 490 on the line; no stall |

Not measured: wheel slip at the faster turn ramp.

## In the host world

Section B, explore and prove: 3,600 runs at each setting on the same mazes and noise (1,200 each with
tiles of 250 mm, 254-267 mm and 250-272 mm). The harness is not in the repo (#82).

| | 150 / 120 / 400 | 200 / 150 / 600 |
|---|---|---|
| Mean time of finished runs | 322 s | 259 s |
| Runs over 8 minutes | 104 | 48 |
| Correct path within 8 minutes | 94.9% | 95.7% |
| Did not finish | 58 | 78 |
| Wrong proved path | 26 | 28 |
| Map with a wrong wall | 34 | 48 |
| Touched a wall | 262 | 387 |

- Only the rise in wall contact is clearly more than chance. It comes from the cruise speed, mostly
  in pivots; the faster turns alone touched less (209 runs) than the old settings.
- Every run with a wrong map had also touched a wall (`docs/postponed-work.md`, wheel slip).
- Section A, 2,000 random mazes: mean 41 s to 33 s; stuck turns 0 to 2.
- A marker 20 mm off its tile's centre is stopped on within 34 mm (17 mm before); the way out of the
  tile still worked in all 240 combinations of start and shift.
