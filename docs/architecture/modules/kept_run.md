# kept_run

The safe run and the fast run: the course driven on the maps the explore run saved. Nothing is explored.

- **Code:** [KeptRun.h](../../../include/mission/KeptRun.h), switched by `MissionParams::kept`
- **Tests:** [test_mission](../../../test/unit/test_mission/), [test_run_loop](../../../test/unit/test_run_loop/)
  (setup); driving is checked on the robot
- **Settings:** [KeptRun.h](../../../include/spec/tuning/KeptRun.h)

## The route

```mermaid
flowchart LR
    start["START"] -->|AExit| m["marker tile"] --> out["way out"] -->|Line, BEntry| e["entry tile"] -->|BExplore| f["FINISH"]
```

Both take the quickest route by estimated time over checked edges.

## Safe against fast

| | Safe | Fast |
|---|---|---|
| Wall readings | correct the map | only steer and stop; the map is trusted |
| Checks the start and entry tiles against the map | yes | no |
| Corners | stop, pivot, go | arcs (130 mm radius) |
| Speed | held at a proven 250 mm/s | a chosen level |
| Line | follows and records it again | drives from the record ([line_profile](line_profile.md)) |
| Saves | the corrected map and the line | nothing |

**Why two:** the safe run gets a sure time on the board and repairs the map; the fast run then spends the last
trial on speed.

## When the safe run finds a new wall

```mermaid
flowchart TB
    w["wall cuts the route"] --> p["run the proof loop until<br/>a checked way exists"]
    p -->|found| go["drive on"]
    p -->|none even optimistically| f["forget all walls once,<br/>look again"]
    f -->|still none| x["fault TargetUnreachable"]
```

## Fast run levels

`KEPT_FAST_LEVELS` is a ladder of cruise speed, acceleration, arc speed and pivot rates; `KEPT_FAST_LEVEL`
picks one (6: 650 mm/s straights, 450 mm/s arcs, 1700 mm/s²). Compile-time checks keep a level within the
wheels' top speed and able to brake in time. Results per level:
[tuning note](../../calibration/2026-12-09-fast-run-tuning.md).

Other speed-ups: it rolls off the marker tile and into Section B without stopping, takes no standing reads,
and uses motor feedforward values measured on the robot.

## Setup

`keptRunRead` loads both maps, the marker tile, the way out and the finish. The run is refused if a map is
missing or damaged, or has no checked way to its goal.

## On the robot

Rehearsal of 2026-12-09: explore, safe and fast in a row with no fault; safe 62.0 s, fast 19.68 s
([log](../../calibration/2026-12-09-three-trials.md)). Not tried: other start tiles or courses.
