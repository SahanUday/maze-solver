# prove

After exploring, drives to look at the few edges that could still give a quicker path. Section A (`AProve`) and
Section B (`BProve`) run the same loop.

- **Code:** [Prove.h](../../../include/mission/Prove.h) (the proof itself is in [maze](maze.md))
- **Tests:** [test_section_b_proof](../../../test/unit/test_section_b_proof/)

## Loop

```mermaid
flowchart TB
    q["explorerProof()"] --> r{"result"}
    r -->|Proved| d["done: path length known"]
    r -->|NotYet| g["drive to that edge's tile<br/>over checked edges"]
    r -->|NoRoute| f["fault"]
    r -->|NoPlacement| u["done, unproved:<br/>the map fits no maze"]
    g --> l["look at the edge"]
    l --> q
```

- If the edge's tile can't be reached over checked edges, the robot looks from the tile on its other side; if
  neither works, the proof ends unproved and the run carries on.
- An edge no sensor answers for is taken as a wall after a few looks, so the loop always ends.
- A wall found on the way that cuts the route is not a fault: the proof just chooses again.
- If nothing could be quicker, nothing is driven.
- In Section A the proof never crosses the start tile (`SECTION_A_PROVE_KEEPS_OUT_OF_START`).

## Interface

`proveStep(pr, ce, params, goal, perception, target)`, one tick: returns `Running`, `Done` or `Fault`. `ProveT<N>`
holds the state; `proved` is the path's length in tiles, 0 if unproved.
