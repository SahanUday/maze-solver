# cell_explorer

Explores a maze tile by tile, or drives it to a chosen tile. Used for both sections.

- **Code:** [CellExplorer.h](../../../include/mission/CellExplorer.h), generic in the maze size
  (`CellExplorerT<N>`)
- **Tests:** [test_mission](../../../test/unit/test_mission/) (arcs, turns, saved-map drives), besides those of
  [maze](maze.md) and [step_cell](step_cell.md); whole runs are checked on the robot

It joins the planner ([maze](maze.md)), the tile step ([step_cell](step_cell.md)), the turn
([motion_primitives](motion_primitives.md)) and [perception](perception.md).

## Phases

```mermaid
stateDiagram-v2
    [*] --> Sense
    state "pick the next tile" as Plan
    Sense --> Plan
    Plan --> Turn: to a side
    Plan --> Step: ahead
    Plan --> BackOut: behind, in a dead end
    Turn --> Sense
    Step --> Plan: on the centre, or rolling through
    Step --> Sense: cut short
    Step --> Arc: corner at speed (fast run)
    Arc --> Step
    BackOut --> Plan
```

| Phase | Does |
|---|---|
| `Sense` | stands and reads the three walls, records what it heard, plans |
| `Turn` | faces the planned tile |
| `Step` | drives one tile, reading the next tile's walls on the way |
| `BackOut` | reverses out of a dead end instead of turning round in it |
| `Arc` | takes a corner without stopping |

## Interface

| Function | Does |
|---|---|
| `cellExplorerReset`, `cellExplorerStart` | map North is the heading at the start |
| `cellExplorerStep(...)` | one tick; returns `Running`, `Explored`, `AtTarget`, `Stopped`, `Braked` or `Fault` |
| `cellExplorerDriveTo(ce, tile)` | drive to a tile over checked edges |
| `cellExplorerDriveKept(...)` | the same on a saved map, by the quickest route |
| `cellExplorerStopHere`, `cellExplorerClearStop` | ask for a stop on the tile ahead (marker, finish) |
| `cellExplorerBeginTurn`, `cellExplorerTurnStep` | a turn the caller needs, with the same retries |
| `cellExplorerEdgeToNew` | an edge that leads somewhere unvisited |

## Keeping the map true

- A silent front may be a wall in the dead zone. The robot turns left so that the right sensor, which has no dead
  zone, looks at that edge. Without that, a front still silent after several looks is taken as a wall.
- Walls read during a cut-short step are thrown away; the robot stands and looks again.
- If no route is left, the map is wiped and explored again a few times (`rescans`), since one bad reading is the
  likeliest cause.
- Too many cut-short steps end the run.

## Recovering

| Situation | Response |
|---|---|
| Dead end | reverse, keeping the same facing; no new readings needed |
| Pivot jammed on a wall | creep clear and turn again, then give up with `StuckTurn` |
| Step stopped short, no wall there | resume to the planned centre |

## Driving to a tile

The route is the shortest over **checked** edges (never guessed ones), avoiding the start tile: re-entering START
before the finish aborts the attempt.

On a **saved map** the route is the quickest by estimated time. The first reading, taken standing, must agree
with the map (`MapMismatch` otherwise): this catches a robot put on the wrong tile. The safe run records what
it reads; the fast run records nothing and takes corners as arcs.

## Arcs

With a frozen map the next corner is known in advance. The step ends at the arc's entry, drives a quarter circle
and continues, chaining corners if needed. A step cut short by a wall takes no arc. The last turn into a goal is
an arc only if the caller asks.
