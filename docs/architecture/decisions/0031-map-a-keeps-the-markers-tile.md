# 0031: Map A keeps the marker's tile

- **Status:** Accepted
- **Date:** 2026-12-03
- **Supersedes:** the last bullet of the blocks in [0030](0030-one-eeprom-layout-for-the-calibration-and-the-maps.md)
  (map A "has no run yet"). The rest of that record stands.

## Context

The three trials start from the same Section A tile, which is announced on the day. Trial 1 explores
Section A until the approach marker is told and stops on its tile; trials 2 and 3 are to drive the
shortest Section A path from the start to that tile, then the line, then Section B
([0017](0017-explore-then-prove-then-run-the-proven-path.md)).

The map is anchored on the start tile (the robot begins at the middle of the map, facing North), so a
saved map is valid for any announced start tile, as long as the robot is put on the same tile, facing
the same way. But the map holds walls only: the marker is a pattern on the floor, told while the robot
steps onto the tile, and nothing on the map says which tile it is. Without it a stored map A cannot say
where Section A's path ends. [0030](0030-one-eeprom-layout-for-the-calibration-and-the-maps.md) left
this for `AProve` (#62), which is not built.

## Decision

**The mission records the map tile the marker was told on, and map A's block keeps it** (known, tile:
two bytes after the map). `AExplore` records it where it ends on the marker, and a straight-through
hand-over records it too. `STORE_MAP_A_FORMAT` is 2. Recording the tile needs no proof, so it is done
now: the proof (#62) only decides whether the path to that tile is the shortest.

Not stored yet: the proved length. It goes in the same block with the next format bump, when `AProve`
produces one.

## Consequences

- Trials 2 and 3 can plan from the start to the marker tile over the saved map's checked edges. No part
  that drives it exists yet.
- A map A saved in format 1 (the map alone) is refused, like any block of another format: nothing has
  run on the robot, so none is expected to hold one. Section A is explored again in the next explore
  run and saved.
- Only the tile is kept, not the heading it was entered with: the way out is read from sensors on the
  tile.
- The operator must put the robot on the same tile facing the same way in trials 2 and 3. Nothing
  checks it.

## Alternatives considered

- **Wait for #62 and store the tile with the proved length.** The tile does not depend on the proof,
  and a stored map without it cannot be used at all.
- **Derive the marker tile from the map.** The marker is not a wall feature. The only tile the map
  singles out is the one the robot stopped on.
- **Keep the tile in its own block.** A tile saved apart from the map it belongs to could come from a
  different run, as the finish would in map B's block ([0030](0030-one-eeprom-layout-for-the-calibration-and-the-maps.md)).
