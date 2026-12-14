# line_follow

Follows the black line over the white ramp and bridge, and notices where it ends.

- **Code:** [LineFollow.h](../../../include/motion/LineFollow.h)
- **Tests:** [test_line_follow](../../../test/unit/test_line_follow/)
- **Settings:** [LineFollow.h](../../../include/spec/tuning/LineFollow.h)

## Interface

`lineFollowBegin(lf, fb, alreadyOnLine)` and `lineFollowStep(lf, params, fb, view, floor, incline, dtMs, out)`,
which returns `Following`, `Searching`, `Ended`, `Lost` or `OnFloor`.

## States

```mermaid
stateDiagram-v2
    Following --> Searching: all white (line lost)
    Searching --> Following: a channel sees the line
    Searching --> Lost: nothing within the timeout
    Following --> OnFloor: board ended onto the Section B floor
```

## Steering

The line's offset from the middle becomes a change of **heading**: `KP_LINE` on the error, `KD_LINE` on its rate,
limited to `LINE_STEER_MAX_DEG`. The gyro loop then drives that heading. The derivative term stops the weaving
that the proportional term alone causes.

## Cases that matter on the course

| Under the array | Meaning | Action |
|---|---|---|
| Anything in the first 500 mm | the gap and the board look like the line's end | never `OnFloor`, never a search; with no line, straight on the way it left Section A |
| All black | the array lifted at the ramp's crest, or bare floor | carry on straight, never "lost" |
| All white | line lost | turn on the spot toward the side it was last seen on |
| All white on the ramp | a tilted array can misread | not a lost line |
| Long black, then white or more black | off the board, on Section B's floor | `OnFloor`: hand over to [bridge_entry](bridge_entry.md) |

- The speed drops as the line moves far off the middle, to take the bend.
- The speed is held (450 mm/s): the position reference keeps moving, so the controller pushes harder over the
  bump at the foot of the ramp instead of stopping on it.
- If the robot still barely moves, extra duty is added until it does.
- The end of the line is judged by distances along the path. The ramp up into Section B ends on the entry tile,
  so the slope is not used. A line that returns within that distance was only a seam.
- The mission also ends the line when walls appear on both sides and the line is out of view.
