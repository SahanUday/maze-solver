# bridge_entry

From the end of the line onto Section B's entry tile: drive in square to the maze and stop on the tile's centre.

- **Code:** [BridgeEntry.h](../../../include/mission/BridgeEntry.h)
- **Tests:** [test_mission](../../../test/unit/test_mission/) (rolling into Section B); the stop is checked on the
  robot
- **Settings:** `ENTRY_*` in [LineFollow.h](../../../include/spec/tuning/LineFollow.h)

## Where to stop

```mermaid
flowchart TB
    start["board ended"] --> sq["drive square to the maze,<br/>centred between the side walls"]
    sq --> m{"what is found?"}
    m -->|entry marker| c["stop on its centre"]
    m -->|only the side walls| w["stop a set distance past<br/>where they began"]
    m -->|neither| f["fault NoMarker"]
```

- The marker is the best answer: it is Section A's design, detected the same way. It is watched for during the
  whole line, so a frame crossed before the board end is told is not lost.
- No distance from the board's end to the tile centre is assumed.
- A wall ahead can only bring the stop nearer.
- The line may lead in off centre, so the heading is steered gently toward the middle using the side walls. Map
  North is the squared heading, not the angle the robot stops at.
- The fast run, when its route goes straight on, rolls into the tile without stopping: on the marker or, if it
  is missed, on the side walls. It drives this stretch no faster than a corner, not at the slower speed
  needed to stop.

## Interface

| Function | Does |
|---|---|
| `bridgeEntryWatch`, `bridgeEntryWalls` | watch for the marker and both walls during the line |
| `bridgeEntrySquare` | maze direction nearest the line's last heading |
| `bridgeEntryBegin`, `bridgeEntryStep` | the drive; returns `Running`, `Done`, `RolledIn`, `NoMarker` or `Stuck` |
