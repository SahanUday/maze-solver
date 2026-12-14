# wall_sense

Turns ultrasonic distances into "wall or open", a steering correction that centres the robot, and the places
where a side wall begins or ends.

- **Code:** [WallSense.h](../../../include/sense/WallSense.h), [WallEdge.h](../../../include/sense/WallEdge.h)
- **Tests:** [test_wall_sense](../../../test/unit/test_wall_sense/)
- **Settings:** [WallFollow.h](../../../include/spec/tuning/WallFollow.h)

## Interface

| Function | Does |
|---|---|
| `wallView(state, params)` | per sensor: valid, distance, and whether it is a wall |
| `wallCenterError(view, params, errMm)` | how far off centre; positive = right of centre |
| `wallSteerTrim(steer, view, params, heading, dt)` | heading offset towards the centre line |
| `wallSteerShiftFrame(steer, delta)` | the heading frame was moved: keep the learned bias with it |
| `sideEdgeStep(edge, ...)` | true when a side wall has just ended or begun, with the odometer position |

## Centring

```mermaid
flowchart LR
    w{"side walls<br/>in view"}
    w -->|both| b["error = (left - right) / 2"]
    w -->|one| o["error = that wall's distance<br/>against the centre distance"]
    w -->|none| n["hold the gyro heading<br/>plus the learned bias"]
    b --> t["trim = kp x error + bias"]
    o --> t
```

- **Why a learned bias:** if the gyro's idea of "straight" is wrong by 3°, a proportional term alone settles
  3 cm off centre. The integral learns that error and keeps applying it through gaps in the walls. A turn drops
  it, and with no wall to confirm it, it fades out.
- **No derivative term:** a sensor refreshes every 60 ms, so a derivative would only spike.
- With both walls in view, if left + right does not match the corridor width, one reading is wrong and there is
  no way to tell which: no centring that tick.
- A silent sensor is neither wall nor open. Code that has to decide treats it as a wall.

## Wall edges

A side reading under one distance is wall, over a larger one is open, and in between (the beam half on the end
of a wall) says nothing. Two new readings of the other kind in a row make an edge. Tile boundaries come from
these edges: see [step_cell](step_cell.md).
