# 0032: Prove Section A, and stop on the marker's tile

- **Status:** Accepted; `AProve` and the place of the map A save are superseded by
  [0033](0033-aprove-is-the-proof-and-aexit-goes-back-to-the-marker.md)
- **Date:** 2026-12-03
- **Supersedes:** the straight-through hand-over from `AExplore` to `AExit`, and the "without stopping"
  in [0011](0011-leave-the-maze-onto-the-line-without-stopping.md); the `AProve` row of
  [0016](0016-cut-the-run-into-parts.md) (the part is now built, and `AExit` is smaller); "when the
  run saves" and the map A block in [0030](0030-one-eeprom-layout-for-the-calibration-and-the-maps.md);
  and "not stored yet: the proved length" in [0031](0031-map-a-keeps-the-markers-tile.md). The rest of
  each stands.

## Context

[0017](0017-explore-then-prove-then-run-the-proven-path.md) asks of Section A what it asks of Section
B: explore until the goal, prove the shortest path to it, and leave with the proof in hand. Until now
`AExplore` ended on the marker, or went straight on out of the maze when the way out was straight ahead
(0011), so there was no tile to stand on and nothing to prove. What the code shows:

- The map is the same explorer and the same proof (by tile count; time is [0018](0018-route-by-estimated-time-and-prove-it.md)) as
  Section B's. Section B's proof loop (look at the unchecked edges on the shortest open path) does not
  depend on the maze size; a second loop for Section A would only be a copy.
- The way out of the marker's tile is read from sensors (a silent echo), not from the map. While
  `AExplore` rolled through the tile, the explorer's own next step could take the way out: an open
  edge to the outside of the arena looks, to the map, like an unvisited tile.
- Re-entering START before the finish aborts the attempt (rules p.5). The explorer already avoids START
  "when another way exists"; a proof that has to look at an edge behind START would not.
- A save with the robot stopped costs time the clock counts. Map A's block is 64 bytes; writing it takes
  about 64 x 3.4 ms = 0.22 s by the datasheet's byte time (not measured on the robot).

## Decision

**`AExplore` always ends stopped on the marker's tile.** The step brakes at once when the marker is told
(`brakeOnStop`: it may already be rolling on through the centre), and the robot stands `senseMs`
reading all three edges, front included. The way out is the edge that heard nothing: a silent side
cannot be a wall; a silent front may be one inside the sensor's dead zone, so a silent side ranks above
a silent front; an edge that heard far is a way into the maze. Two edges as good as each other, or
none open, is `NoLine` (the robot does not guess the way out of the maze). The exit is marked a wall on
the map, so no later part of the explorer can plan through it, and its direction is kept with the tile.

**`AProve` is a new part, always after `AExplore` in a competition run.** One `ProveT<N>` / `proveStep`
(`Prove.h`) is the proof loop, taken from Section B and shared with it. `AProve` explores what is left
(`wallsOnly`, the tiles `AExplore` did not enter), proves the shortest start-to-marker path by tile
count, drives back to the marker's tile over checked edges and stops on it. When nothing is left to
prove it ends at once, on the tile it already stands on.

**`AExit` stays a part, and shrinks:** turn to the recorded exit edge (nothing if already facing it),
drive straight over the strip and the gap, hand over to the line. It stays a part because it is the
only one that needs the floor pattern, the approach and the hand-over, and because a run can then end
on the marker's tile after `AExplore` or after `AProve` (a part range, tested) without a line to
follow. Folding it into `AProve` would make the proof know the line.

**Staying out of START is switchable, on by default.** `CellExplorerParams::keepOutOfStart` (set for
`AProve` from `SECTION_A_PROVE_KEEPS_OUT_OF_START`, true) makes `explorerPlan` and `explorerRoute` refuse
the start tile instead of falling back to it, in the explorer and in the proof's reachability check.
What lies only behind START is then not explored, and a look that could be reached only through it ends
the proof unproved (`proved` 0). `AExplore` keeps "avoid START when another way exists": it must be
able to reach the marker whatever the maze. If the officials rule that crossing START inside Section A
is fine, one constant turns it off.

**Map A is saved when Section A's last part ends, with the robot stopped on the marker's tile, before
`AExit`.** The block holds the map, the marker's tile, the way out (known, direction) and the proved
length (0 when unproved), and is 64 bytes (format 3, `STORE_MAP_A_FORMAT`); it ends exactly at map B's
first slot, so it has no spare byte. The path itself is not stored: it is the shortest route over the
checked edges between two tiles, recomputed from the map. The save **first makes both of map B's slots
unreadable** (one byte of each good slot's CRC, read, inverted, written, checked), then writes map A, and
`RunSave` forgets its map B slot and sequence. A map B from an earlier run was built for an earlier map
A; with the new map A it must not pair with it, and a power cut between the two writes leaves no map B
rather than a mismatched one. Map B is still saved at the finish and after `BProve`, as before.

## Consequences

- The robot stands still twice in Section A's end where it did not: on the marker (reading three edges,
  about `senseMs`) and for the save. Both are time on the clock, not measured on the robot.
- The way out is no longer found by the map or by luck of the explorer's plan: a tile whose three
  edges all read as walls stops the run with `NoLine` before the robot drives anywhere.
- With the default, a Section A whose proof needs a look behind START ends unproved, and the stored
  proved length is 0. The three-trial strategy treats that as "no proof" ([0017](0017-explore-then-prove-then-run-the-proven-path.md)).
- A format 2 map A is refused like any block of another format; Section A is explored again and saved.
- Map B is lost whenever map A is saved. A trial that explores Section A and does not reach Section B's
  finish leaves no map B.
- A run whose last part is `AExplore` (with a line calibration) stops on the marker's tile with the way
  out known, and saves map A with proved length 0.
- `PartStatus::DoneHold` is gone: nothing ends a part with the wheels held but no stop to hand over.

## Alternatives considered

- **Hand over straight through when the way out is ahead** (0011). Saves the stop, but the explorer
  must then also leave the maze before it has explored the rest, so there is no proof and no map to
  save before the line. Rejected for the proof's sake.
- **Cross START when the proof needs it.** The proof is complete, but a re-entry is an abort under the
  rules as read; with the switch the choice stays with whoever settles that.
- **Never save map A before the finish** (as 0030). A run that crossed the bridge but never reached
  Section B's finish would have no map A to use, and the time at the finish is worth more.
- **Save map A without invalidating map B.** An old map B could be read with a new map A: a map from a
  different arena layout used as the continuation of this one.
- **A second proof loop for Section A.** Two copies of the same state machine, drifting apart.
