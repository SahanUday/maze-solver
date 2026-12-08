# maze

Exploration of an unknown grid from an unknown start tile. Pure logic in `lib/maze/Maze.h`: no
hardware, no `Arduino.h`, tested on the PC by `test/unit/test_maze/`. The proof is in `lib/maze/Proof.h`,
where the maze can lie in the map in `lib/maze/Placement.h`, what a route costs in `lib/maze/Cost.h`.
Decisions: [0009](../decisions/0009-explore-in-a-start-relative-map.md),
[0034](../decisions/0034-plan-on-where-the-maze-lies-not-on-a-copy.md),
[0035](../decisions/0035-cost-the-route-by-estimated-time.md).

## Interface

- `ExplorerT<N>` - the map of an N x N maze (`cell[]`, `visited[]`), the planner's scratch, `pos` and
  `heading`.
  Its cell `kStart` is where the run began; North is the start heading. `Explorer` is the Section A
  map (N = 4, with `kSide`, `kCells`, `kStartCell`); Section B is `ExplorerT<SECTION_B_SIZE_TILES>`
  ([0014](../decisions/0014-explore-section-b-in-a-start-relative-map.md)).
- `explorerInit(e)` - empty map, at the start cell, facing North.
- `explorerObserve(e, front, left, right)` - walls heard from the current cell, relative to the
  heading; marks the cell visited. `false` means no wall *or* not heard.
- `explorerObserveOpen(e, front, left, right)` - the edges heard open from the current cell.
- `explorerVisited(e, idx)` - the robot has been in the cell. `markWall`, `markOpen` and `markVisited`
  are what the observations use.
- `explorerPlan(e, step, mustAvoidStart)` - first step toward the nearest unvisited cell, keeping out of
  the start tile when another way exists; with `mustAvoidStart` never through it, so an unvisited cell
  reachable only through it is not planned to. `false` when none is reachable.
- `explorerFace(e, dir)`, `explorerAdvance(e)` - record a turn, and a move of one tile (refused
  through a known wall or off the map).
- `explorerAgrees(e, front, left, right)` - the walls heard standing (`EdgeHeard`: answered, and a
  wall or not) against a map kept from an earlier run, from where it has the robot (`pos`, `heading`):
  `Agrees`, `Disagrees` (an edge heard and looked at on the map is otherwise, either way: a wall where
  the map is open, or open where it has a wall) or `NothingCompared` (no edge was both). A silent
  sensor and an edge the map never looked at say nothing. The explorer's start check uses it
  ([cell_explorer](cell_explorer.md)).
- `explorerRetreat(e)` - one tile back, still facing the same way: an `explorerAdvance` undone (a move
  that did not happen), or a cell left in reverse over the edge it was entered by. Refused only off
  the map.
- `explorerRescan(e)` - forget every wall, checked edge and visit, keep the pose.
- `explorerPlacements(e, goal)` (`Placement.h`) - where the N x N maze can lie in the map: a mask of
  column offsets and one of row offsets (bit k: the maze's first column or row is map column or row k),
  every pair allowed. `any()` is false when the tiles the robot has been on do not fit in one maze.
- `CostModel` (`Cost.h`) - ticks of a straight of k tiles and of a quarter and a half turn. `timeCost(...)`
  builds one; `kRouteCost` is the firmware's, from `spec/tuning/RoutePlan.h`.
- `explorerProof(e, from, goal, model)` (`Proof.h`) - is the best known route from `from` to `goal` the
  cheapest it can be? `Proved` with its `cost` and `steps`; `NotYet` with the cell and direction of the
  first unchecked edge on the best possible route (and its cost); `NoRoute`; or `NoPlacement` (no maze
  fits the tiles visited and the checked edges). The start heading is North. It uses the planner's
  scratch and stores nothing.
- `explorerPlanRoute(e, goal, model, mustAvoidStart, route)` and `explorerRouteNext(e, route, step)`
  (`Proof.h`) - the cheapest way by the cost model over checked edges from where the map's robot stands, facing
  as it does, keeping out of the start tile as `explorerRoute` does; then its step from the tile the robot is
  on. The way stays in the planner's scratch until the next plan or proof. `explorerRouteNext` is false off the
  way or with a wall recorded on the rest of it. `explorerRouteStepFrom(e, route, tile, step)` is the same from
  any tile of the way, for looking ahead (a corner taken as an arc).
- `explorerForgetWalls(e)` - every wall back to not looked at, open edges kept
  ([kept_run](kept_run.md)).
- `explorerRoute(e, from, goal, step, mustAvoidStart)` (`Proof.h`) - the first step of the shortest path
  from `from` to `goal` over checked edges, keeping out of the start tile when another way exists (never
  through it with `mustAvoidStart`). `false` when there is none or `from` is the goal. The explorer's drive-to-tile mode uses it.

## How it works

One cell visit: observe, plan, turn to the step and observe again (the new front may be an edge
nothing has looked at), then drive.

A cell byte holds the four walls (bits 0-3, N E S W) and the same four edges as *checked* (bits 4-7):
an edge is unknown until a sensor has looked at it, then open or a wall. A wall is always checked.
Both are stored on both cells that share the edge. A wall is never erased. "Open" is set only from a
sensor that heard the edge open, never from a guess.

Planning is a breadth-first search over edges that are not walls, expanding straight, right, left,
back, and stopping at the first unvisited cell it finds, which is also the nearest. It runs first
with the start tile closed and again with it open if that finds nothing. Each cell's scratch byte is
the first step of the way to it.

The proof searches over edges that are not walls: *closed* lets only checked edges pass, so its cost is
the cheapest known (`K`); *open* lets every edge pass, but only inside the maze, so its cost is the
cheapest route there could be (`L`). Equal: no unchecked edge can do better. Unequal: the open route has
an unchecked edge, and the one nearest the start is where to look next.

The search is over (tile, heading) states in one window, with edges that are a turn in place or a straight
of up to 15 tiles, each costed by the `CostModel`. Tiles whose cost changed wait in a queue (each once)
until nothing improves; a label not below the best so far is dropped. `K` runs in the box of what the
checked edges reach, which lies inside the maze; a box wider than N (a stray "open" through an outer wall)
is not trusted, and `K` is the cheapest closed route inside an allowed placement. With
the tile-count model it is a breadth-first search.

Where the maze lies is not always certain. The start tile is the map's centre, so the maze's first
column and row are each at offset 0..N-1, and only tiles the robot has been on bound them: the start,
the tile it stands on, the goal (stopped on, so not visited) and every visited tile. Each bounds one
axis, so the allowed placements are the column masks times the row masks. The open search runs once per
placement inside its window and the cheapest wins; the maze that is there is one of them, so
`L <= true cost <= K`. An edge heard open is not used to bound the maze: one stray echo through an
outer wall would move it. The proof is only as good as the readings: a wall recorded wrongly is never
erased, so a path "proved" around it may not be the true shortest.

## Invariants

- The (2N-1) square map holds any N x N start: the robot is at most N-1 tiles from the start tile in
  any direction. Cells are indexed with a byte up to 255 of them and with 16 bits beyond.
- A forward drive follows an observation whose front reading was heard. The planner treats an
  unobserved edge as open.
- No recursion and no heap. One `Explorer` is about 350 B; `ExplorerT<9>` is about 2.2 KB (the search's cost and parent are 3 B per state).

## Status

Host tests (`env:native`, `env:native_san`). A simulator runs the photo maze from all 16 tiles and
4 headings: every start reaches the white tile without driving into a wall, in at most 31 tile
moves, and still does with 40 % of the side readings missed (5 seeds each). Every checked edge in
the map is what the maze has there. The start tile is re-entered in 10 of the 60 runs that do not
start on the white tile, all starts whose only way on goes through it. Ignoring walls in the planner
fails six tests.

The maze in the test was read from the photograph of the arena and its eight wall edges checked
against it; it has not been measured in the arena. It ran on the robot as part of the Section A run
at the mid-evaluation (tag `v0.1-section-a`). There is no motion, turn or finish-detection code in
this module.

The proof is tested on random mazes with loops on the Section A and Section B maps: from a start tile
and a goal it looks at the edge the proof names until it says proved, in each of the three models, and
the cost is the true cheapest of an exhaustive search over the maze itself. A maze where the fewest
tiles (6) is not the fastest route (8 tiles, 1,533 ticks) is a table row; maps with some edges
checked, some tiles visited and now and then a tile that fits no maze are compared with an exhaustive
search over every simple path, status, cost and all. Ignoring the model, making turns free, dropping
labels too early, a stray open edge that makes the box too wide dropping the proof, or the check of a checked route shorter
than every open one each fails a test. Letting unchecked edges pass the closed search, or naming the
farthest unchecked edge instead of the nearest, also.

The placements are tested against a brute force over every window offset from -N to 2N (random
evidence, contradictions included, open edges marked and ignored) and on the random-maze proof, where
the maze that is there must stay allowed. Leaving out the goal, the robot's tile, the visited tiles or
the window in the search each fails a test. The open search runs up to once per placement (not timed on
the AVR; label updates per call counted on the host in
[0035](../decisions/0035-cost-the-route-by-estimated-time.md)).

`explorerRoute` is tested through the explorer (`test_section_a`, [cell_explorer](cell_explorer.md)); the
start-tile avoidance of the plan and the route on its own, with and without another way round, in
`test_maze`.

A test on the 17x17 map (`ExplorerT<9>`) plans a 96-tile serpentine to the far corner. The Section B
map has not run on the robot.

`explorerAheadVisited(e)` is true when the cell in the heading direction has been entered: its walls
were all looked at from inside, so the shared edge is settled whatever the front sensor says now.
