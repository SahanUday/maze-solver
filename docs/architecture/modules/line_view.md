# line_view

Where the line is under the IR array, from one sweep.

- **Code:** [LineView.h](../../../include/sense/LineView.h)
- **Tests:** [test_line_view](../../../test/unit/test_line_view/)

## Interface

`lineView(norm, mask, usable, pitchMm, d1OnRight)` returns a `LineView`:

| Field | Meaning |
|---|---|
| `valid` | at least one channel is usable; if false, the next three are false too |
| `onLine` | some channels black, some white |
| `allBlack` | bare maze floor, or the array lifted off it |
| `allWhite` | off the line, or on a white tile |
| `errMm` | centre of the black channels, mm from the array's middle, positive to the **left** |

## How it works

`errMm` is the average position of the black channels, weighted by how dark each is. Channels are 8 mm apart.
On this robot D1 is the right end (`IR_D1_ON_RIGHT`).

The maze floor is black, so `allBlack` is the normal state inside the maze.
