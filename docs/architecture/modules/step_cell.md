# step_cell

Drives from one tile centre to the next, reading the walls of the new tile on the way.

- **Code:** [StepCell.h](../../../include/mission/StepCell.h)
- **Tests:** [test_step_cell](../../../test/unit/test_step_cell/)
- **Settings:** [WallFollow.h](../../../include/spec/tuning/WallFollow.h),
  [Motion.h](../../../include/spec/tuning/Motion.h)

## One step

```mermaid
flowchart LR
    a["tile centre"] --> b["drive<br/>centred on the walls"]
    b --> c["sample window:<br/>vote on front, left, right"]
    c --> d{"wallsReady<br/>before the centre"}
    d -->|straight on| e["roll through"]
    d -->|turn or no answer| f["stop on the centre"]
```

Straight runs never stop between tiles. If the caller gives no answer in time the robot simply stops on the
centre, which is safe.

A wall is present if it was seen at least as often as open. A sensor that heard nothing all window counts as a
wall, with a flag, so a caller can record only what was really heard.

## Interface

| Function | Does |
|---|---|
| `stepCellBegin`, `stepCellStep` | start a step; one tick, returns the move status |
| `stepCellContinue` | the next tile is straight on |
| `stepCellBeginBack`, `stepCellBackStep` | reverse one tile |
| `stepCellBeginToArc` and relatives | a step that ends in, or leaves, an arc |
| `stepCellCells`, `stepCellResume` | after a cut-short step: tiles covered, or carry on |
| `stepCellTakeHeadingFix` | gyro correction measured from the walls |
| `stepCellPitch` | the learned tile size |

## The wall ahead

Two echoes that agree fix where the wall is on the odometer, so one stray echo can't. It is used two ways:

- **Drift correction:** the tile centre is a known distance short of the wall.
- **Safety stop:** if the robot would run into it, the stop is pulled in. A move never stops closer than the
  robot can brake.

A step that starts with no clear way waits a moment for an echo; if none comes the wall is taken to be in the
sensor's dead zone and the robot doesn't move.

## Tile boundaries

The arena's tiles are not all one size, so the robot measures them. Where a side wall **ends or begins** is a
tile boundary ([wall_sense](wall_sense.md)). The step corrects its target to half a tile past it and learns the
tile size from the spacing between boundaries. An edge far from where a boundary is expected is ignored.

## Heading correction

Driving along a wall, the change in side distance shows the robot's real angle to the corridor. Over a long
enough stretch that is accurate to about 1°, so the difference from the gyro is handed back. Without this the
gyro error would grow all run.

## Arcs

A step toward a corner ends one radius short of the tile centre. The fast run places that point by the map's
wall straight ahead, up to two tiles past the corner tile, so the odometer's error does not carry from corner to
corner:

```mermaid
flowchart LR
    r["front readings,<br/>kept across moves"] --> p{"two that agree,<br/>square to the way in,<br/>near the plan?"}
    m["the map's wall ahead"] --> p
    p -->|yes| w["entry where the wall puts it"]
    p -->|no| o["entry by the odometer"]
```

- Readings are kept across moves because in a chain of corners they come as the arc before ends.
- An arc that has barely begun can still be put off.
- Where the map gives no wall, only the corner tile's own front wall may move the point, within half a tile.
- The leg after an arc allows for how far off centre the arc was entered and came out: from the side walls, else
  from how wide an arc usually comes out.

## Reversing

The length is what the last move really drove, divided over its tiles, so reversing returns to where the move
began. The gyro and side walls hold the line (mirrored, as the robot drives backwards).
