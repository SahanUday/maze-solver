# marker_exit

Gets from Section A's approach marker out onto the line.

- **Code:** [MarkerExit.h](../../../include/mission/MarkerExit.h)
- **Tests:** [test_mission](../../../test/unit/test_mission/) (the way-out choice),
  [test_floor_pattern](../../../test/unit/test_floor_pattern/) (the hand-over)

## Flow

```mermaid
flowchart TB
    subgraph explore["AExplore"]
        tell["marker seen under the array"] --> stop["brake on the tile"]
        stop --> read["read all three sides,<br/>pick the way out"]
        read --> mark["mark that edge a wall,<br/>remember its direction"]
    end
    mark --> prove["AProve"]
    prove --> ret
    subgraph exit["AExit"]
        ret["drive back to the marker tile"] --> turn["turn to the way out"]
        turn --> go["straight over the strip and gap"]
        go --> hand["line seen: hand over"]
    end
```

## Finding the marker

[floor_pattern](floor_pattern.md) reports white, black, white under the array. It is fed only while driving: a
turn would sweep the array across the frame without moving. `Air` is read as black here: the black box reads
almost as high as air. A marker laid off centre may end a step half
crossed; the step then carries on a little until it is told.

## Choosing the way out

Standing on the marker, the robot listens for `senseMs`:

1. Only edges that aren't known walls and lead somewhere unvisited can be the exit.
2. An edge whose median distance is under the wall threshold is a wall.
3. Of the rest, the one that heard **farthest** wins: a tile's far wall is near, the room beyond the exit is not.
   A silent front counts slightly less than a silent side, because a front wall can hide in the dead zone.
4. A tie, or no candidate, is the fault `NoLine`. The robot never guesses.

## Driving out

The line starts past a black strip and a gap. The hand-over is at the first line view after the gap, or, if the
gap didn't read as air, at a line view 230 mm past the marker (`BRIDGE_HANDOVER_NO_GAP_MM`). No line within
reach is `NoLine`.

The exit edge is a wall on the map from the moment it is known, so no route ever goes through it.
