# floor_pattern

What passes under the IR array as the robot drives: the approach marker, the gap before the ramp, and the
white of the finish tile.

- **Code:** [FloorPattern.h](../../../include/sense/FloorPattern.h)
- **Tests:** [test_floor_pattern](../../../test/unit/test_floor_pattern/)
- **Settings:** [tuning/FloorPattern.h](../../../include/spec/tuning/FloorPattern.h); marker sizes in
  [Arena.h](../../../include/spec/measurements/Arena.h)

## Interface

| Function | Does |
|---|---|
| `classifyFloor(view, raw, ...)` | one sweep to `Black`, `White`, `Air` or `Mixed` |
| `floorPatternStep(...)` | returns `Marker` (with the middle of its black box) or `Gap` |
| `floorPatternMarkerUnderWay`, `...Pending` | a marker half crossed: drive a little farther, or accept it |
| `floorRunStep(...)`, `whiteRunStep(...)` | how far one class has lasted without a break |
| `airAsBlack(cls)` | read `Air` as `Black` (Section B's floor and marker A's box read as high as air) |

## What it recognises

Everything is a **length along the path**, measured with the odometer, so it does not depend on speed.

| Feature | Pattern under the array |
|---|---|
| Approach marker | white (about 36 mm), black (about 118 mm), white (about 37 mm) |
| Gap before the ramp | air: nearly all channels at full scale, for a minimum length |
| Finish tile | white for at least `FINISH_WHITE_MIN_MM` (80 mm) |

```mermaid
flowchart LR
    a["white frame<br/>25-55 mm"] --> b["black box<br/>right size"] --> c["white frame<br/>wide enough"] --> m["Marker told"]
```

- A change shorter than the glitch length is noise.
- A `Mixed` sweep (an edge, or the line) never changes the run in progress, so crossing at an angle is fine.
- The long white of the START tile can't match: a marker frame is at most 55 mm.
- A marker's frame white is 36 mm, so it can never be mistaken for the 80 mm of the finish.
- Backing up shortens a white run; turning on the spot does not change it.

## Limits

The line between "air" and "black floor" is only a few counts, measured on one floor in one lighting.
