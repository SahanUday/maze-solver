# maze

The map of an unknown grid maze, exploration planning, route costs and the shortest-path proof.

- **Code:** [Maze.h](../../../lib/maze/Maze.h), [Proof.h](../../../lib/maze/Proof.h),
  [Placement.h](../../../lib/maze/Placement.h), [Cost.h](../../../lib/maze/Cost.h)
- **Tests:** [test_maze](../../../test/unit/test_maze/)
- **Settings:** [RoutePlan.h](../../../include/spec/tuning/RoutePlan.h)

## The map

The robot doesn't know where it is in the maze, so the map is **start-relative**: the start tile is the centre of
a `(2N-1) x (2N-1)` grid and North is the start heading. Any `N x N` maze fits around it: 7 x 7 for Section A,
17 x 17 for Section B.

Each cell is one byte: four wall bits and four "checked" bits (N, E, S, W). An edge is unknown until a sensor has
looked at it, then open or wall. A reading never erases a wall, and "open" is set only from a sensor that heard it open.

## Exploring

Breadth-first search to the **nearest unvisited tile**, trying straight, right, left, back, and keeping out of the
start tile when another way exists.

```mermaid
flowchart LR
    o["observe walls"] --> p["plan to nearest<br/>unvisited tile"] --> m["turn and drive"] --> o
```

## Route cost

`CostModel` prices a straight of k tiles and a quarter or half turn in time. The proof and the safe and fast runs
use the quickest route, not the one with the fewest tiles: a longer route with fewer turns often wins.

## Proving the shortest path

Exploring everything is not needed. The proof compares two costs:

- **K**, the best route using only edges **known** to be open: what we can drive now.
- **L**, the best route if every unchecked edge were open: the best that could exist.

```mermaid
flowchart TB
    c{"K = L ?"}
    c -->|yes| done["proved: nothing can be quicker"]
    c -->|no| look["look at the first unchecked edge<br/>on the optimistic route"]
    look --> c
```

Where the maze lies inside the big map is not known exactly. The tiles the robot has stood on limit it
(`explorerPlacements`), and the optimistic route is searched only inside placements that are still possible.

## Interface

| Function | Does |
|---|---|
| `explorerInit`, `explorerRescan` | empty map; forget walls and visits but keep the pose |
| `explorerObserve`, `explorerObserveOpen` | record walls and open edges heard |
| `explorerPlan` | first step toward the nearest unvisited tile |
| `explorerFace`, `explorerAdvance`, `explorerRetreat` | record a turn, a move, a reverse |
| `explorerAgrees` | do the walls heard now match a saved map? |
| `explorerRoute` | shortest path over checked edges |
| `explorerPlanRoute`, `explorerRouteNext` | quickest path by cost, then its next step |
| `explorerPlacements` | where the maze can lie in the map |
| `explorerProof` | `Proved`, `NotYet` (with the edge to look at), `NoRoute` or `NoPlacement` |
| `explorerForgetWalls` | drop walls but keep open edges |

## Limits

- The proof is only as good as the readings: a wall recorded wrongly stays.
- No heap and no recursion. A Section A map is about 350 bytes, a Section B map about 2.2 KB.
