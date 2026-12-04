# prove

The proof that the best known path from the map's start tile to a goal tile is the shortest it can be,
by looking at the edges that could still shorten it. Pure logic in `include/mission/Prove.h`, generic
in the maze size, so Section A's `AProve` (4x4, goal: the marker's tile) and Section B's `BProve` (9x9
map of 17x17 cells, goal: the finish) run one loop. Tested without a world in
`test/unit/test_section_b_proof/` and through the mission manager in `test/integration/test_section_a/`
and `test/integration/test_section_b/`. Decisions:
[0018](../decisions/0018-route-by-estimated-time-and-prove-it.md),
[0035](../decisions/0035-cost-the-route-by-a-model-chosen-in-the-spec.md) (the route cost is the spec's `ROUTE_COST`) and
[0033](../decisions/0033-aprove-is-the-proof-and-aexit-goes-back-to-the-marker.md).

## Interface

- `ProveT<N>` - the state: the step (`Check`, `Go`, `Look`), the edge last looked at and its tries, how
  many looks, the length proved (`proved`, 0 until proved or if it ended unproved), the `fault`. The
  mission holds one per section: `MissionManager::proveA`, and `SectionB` is one.
- `proveStep(pr, ce, params, goal, perception, target)` - one tick. `ProveStatus::Running`, `Done`
  (proved, or ended unproved) or `Fault` (`pr.fault`). It drives the explorer in its drive-to-tile
  mode ([cell_explorer](cell_explorer.md)) and fills a `MotionTarget`.

## How it works

Each round reads `explorerProof(map, start, goal, kRouteCost)` ([maze](maze.md)):

1. `Proved`: done, `pr.proved` is the route's length in tiles. Nothing is driven when nothing can be cheaper.
   `NoPlacement`: the tiles visited fit in no maze (the map is wrong): done, unproved.
2. `NoRoute`: no path even with every unchecked edge open; a fault.
3. `NotYet`: an unchecked edge on the cheapest open route could still lower its cost. The robot drives to
   that edge's tile over checked edges (`cellExplorerDriveTo`). The proof names the tile by what the
   start tile reaches, so with no checked way to it from where the robot stands, the robot looks from
   the tile on the edge's other side instead; with no way to either, the proof ends unproved (`Done`,
   `proved` 0). If arriving has not checked the edge, the robot turns to face it and stands to read it,
   which marks it checked, as a wall or open. A wall seen on the way that cuts the route is not a fault:
   the proof chooses again. Then the next round.

An edge nothing answers for stays unchecked, which would repeat the same look for ever. After
`frontTries` looks at the same edge it is taken as a wall, as the explorer takes a front that stays
silent.

**Keeping out of the start tile.** With `CellExplorerParams::keepOutOfStart` the reachability check and
every route refuse the start tile (re-entering START before the finish aborts the attempt, rules p.5).
A look that can be reached only through it ends the proof unproved. Section A sets it
(`MissionParams::proveKeepsOutOfStart`, `SECTION_A_PROVE_KEEPS_OUT_OF_START`); Section B's start is its
entry tile and does not.

**Where it ends.** Wherever the last look left the robot. The part that follows goes from there: in
Section A `AExit` drives back to the marker's tile ([marker_exit](marker_exit.md)).

**No time limit.** The firmware ends no run on time ([0022](../decisions/0022-no-run-ends-on-time.md)):
the proof runs until it is proved, ends unproved or faults, however long that takes.

## Invariants

- The proof's look at an edge ends: a silent one becomes a wall after `frontTries` looks.
- With `keepOutOfStart` the map position is never the start tile while proving.
- The proof stores nothing but the length; the walls it reads are the explorer's map.

## Status

Host tests: the proof of Section B (16 runs) and of Section A from every start and heading of the photo
maze and on random mazes with the marker on every corner: the proved length is the true shortest path by
tile count (the route cost is `TileCount`), or, kept out of the start tile, 0 when the look it needs lies behind it. Not run on the robot in this
form.
