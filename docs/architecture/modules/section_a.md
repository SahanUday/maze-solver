# section_a

`AProve`: the second part of Section A. It explores what `AExplore` left, proves that the best known path
from the start tile to the marker's tile is the shortest it can be, and drives back to the marker's tile.
Pure logic in `include/mission/SectionA.h` over the proof loop in `include/mission/Prove.h` (shared with
Section B, [section_b](section_b.md)), tested through the mission manager
(`test/integration/test_section_a/`) and `test/unit/test_section_b_proof/`. Decision:
[0032](../decisions/0032-prove-section-a-and-stop-on-the-marker-tile.md).

## Interface

- `ProveT<N>`, `proveStep(pr, ce, params, goal, perception, target)` (`Prove.h`) - the proof of the path
  from the map's start tile to `goal`, one tick at a time: `ProveStatus::Running`, `Done` (proved, or
  ended unproved with `proved` 0) or `Fault` (`pr.fault`). `pr.proved` is the length in tiles, `pr.looks`
  the edges looked at.
- `SectionA` - a `ProveT<SECTION_A_SIZE_TILES>` and the `AProvePhase` (`Begin`, `Explore`, `Prove`,
  `Return`, `Back`).
- `sectionAProveBegin(sa)` - reset the state; the first step then explores if an unvisited tile is
  reachable, else goes straight to the proof.
- `sectionAProveStep(sa, ce, params, marker, perception, target)` - one tick; `marker` is the marker's
  map tile.
- `CellExplorerParams::keepOutOfStart` (set from `MissionParams::proveKeepsOutOfStart`,
  `SECTION_A_PROVE_KEEPS_OUT_OF_START`, true) - see below.

## How it works

The robot starts on the marker's tile, stopped, the way out marked a wall on the map. `AProve` runs the
explorer with `wallsOnly` (the marker is not looked for again), so it can not leave through the way out:
that edge is a known wall.

1. **Explore:** `cellExplorerStep` until every tile it may reach has been entered (`Explored`). With
   nothing left (`explorerPlan` finds no unvisited tile) the phase is skipped.
2. **Prove:** `proveStep`. Each round reads `explorerProof(map, start, marker)` ([maze](maze.md)): proved
   (length kept), or the first unchecked edge on the shortest open path. The robot drives to a tile
   beside that edge over checked edges and, if arriving has not checked the edge, faces it and stands to
   read it. A wall seen on the way that cuts the route makes it choose again. A look that records
   nothing (no echo either way) is tried `frontTries` times and then taken as a wall, as the explorer
   takes a silent front. A look that is out of reach ends the proof unproved.
3. **Return:** the robot drives back to the marker's tile over checked edges (`cellExplorerDriveTo`),
   stops on the centre (`AtTarget`) and the part ends. When it is already on it nothing is driven.

**Staying out of the start tile.** Re-entering START before the finish aborts the attempt (rules p.5). With
`keepOutOfStart` the planner and every route in this part refuse the start tile, so what lies only
behind it is not explored, and the proof asks only for looks that can be reached without it: if it needs
one that cannot, it ends unproved (`proved` 0, stored as such). With the switch off the part crosses
START when it must, and proves everything it can reach. `AExplore` is not affected: it avoids START only
"when another way exists".

The map is saved when this part ends, with the robot standing on the marker's tile, before `AExit`
([storage](storage.md)).

## Invariants

- One proof loop: Section A's and Section B's are the same code with the maze size as the only difference.
- The proof is by tile count. Estimating time is #76.
- With `keepOutOfStart`, the map position is never the start tile in this part.
- The part ends on the marker's tile, on its centre, stopped.

## Status

Host tests (ray-cast walls, plant with stiction): from every start tile and heading of the photo maze, in
both settings, the proved length is the true shortest by tile count, the robot ends on the marker's tile
within 40 mm, never leaves through the way out, and goes on to the line; kept out of the start tile it
never enters it. Random mazes with the marker on every corner and the way out through either outer
wall: the proved length is the true shortest or, kept out of the start tile, 0, and the run goes on to
the line (within 50 mm of the centre). A corridor with a tile behind the start tile shows the switch:
kept out, that tile is not visited. `test_maze` covers the plan and the route kept out of the start tile
on their own, and `test_section_b_proof` the look that is not driven to when it lies behind it.

Not run on the robot. In the host world a random maze with the switch off failed once, in a turn after
the explorer had stopped 36 mm short of a tile centre where no side wall let it measure the tile: it
clipped the end of the next corridor's wall and the plant stalled. That is the explorer's centring,
which `AProve` did not change; the default setting did not meet it in 600 random runs.
