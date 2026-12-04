# 0034: Plan on where the maze lies, not on a copy

- **Status:** Superseded by [0035](0035-cost-the-route-by-a-model-chosen-in-the-spec.md) (`K` over the whole map)
- **Date:** 2026-12-04
- **Supersedes:** in [0019](0019-section-b-worst-case-map-and-fold-for-planning.md), the copy of the
  explore map into a 9x9 map and "the planner never runs on an unfolded map". The rest of 0019 stands.

## Context

Both explore maps are start-relative and `(2N-1)` square, with the real N x N maze somewhere inside
(Section A: 4x4 in 7x7, start anywhere; Section B: 9x9 in 17x17, entry facing not stated). The proof
([0018](0018-route-by-estimated-time-and-prove-it.md)) flooded the whole map with every unchecked edge
open, so its best possible path could run through tiles outside the maze. 0019 planned to copy the map
into the real 9x9 once its position was certain. What the code and the rules show:

- What is certain is only where the robot has been. Sonar cannot tell an outer wall from an inner one,
  so "outer walls heard" never fixes the position, and a finish near the entry leaves it open.
- A checked-open edge is not certain: one stray echo through an outer wall puts a tile outside the
  maze inside it. In a host replay of 45,000 such readings, a window built from open edges gave no
  placement in up to 62 % and a wrong proof in up to 1 %; today's whole-map proof gave neither.
- The tile Section B stops on at the finish is never marked visited (16 of 16 host runs), so the goal
  has to be named. Section A's marker tile is visited with all four edges checked.
- Rules p.3 call the bridge tiles corner tiles but put the approach marker on "the tile immediately
  before" them, so whether the marker tile is a corner is not stated.

## Decision

**The proof asks where the maze can lie, and floods inside each possibility.** The start tile is the
map's centre, so the maze's first column and its first row are each at map offset 0..N-1. A placement
is allowed when its N x N window holds the start, the tile the robot stands on, the goal and every
visited tile. Each is a bound on one axis, so the placements are a set of column offsets (`cols`) times
a set of row offsets (`rows`), two bitmasks (`Placement.h`, a function of the map, nothing stored).
Nothing else is used: no open edge, no wall, no assumption about the entry, the exit, a corner or the
start and finish tiles.

`explorerProof` floods the closed map once over the whole map (`K`: the checked edges are inside the
maze whatever the placement) and the open map once per allowed placement, inside its window (`L`
is the shortest of them). The maze that is there is one of the placements and its open map contains the
true maze, so `L <= true length <= K`, and `K == L` still proves the path. With no allowed placement,
or a checked path shorter than every open one (it leaves each window), the map fits no maze:
`ProofStatus::NoPlacement`, and the proof ends unproved.

## Consequences

- No new state: the maps, `ProveT`, the mission and the EEPROM layout are unchanged, and a stored map
  needs no new field. Map B stays 17x17 (0030).
- The 17x17 map is still what the explorer uses. Only the proof is bounded; the explorer can still plan
  through tiles outside the maze when it has no closed edge (Section B placed alone).
- The proof makes up to one open flood per placement: 1 to 72 in Section B (about 2 on average in a
  host experiment), 1 to 12 in Section A, against one before. Not timed on the AVR.
- Host experiment (scratch, not in the repo, so not reproducible from it; perfect sensing, random
  mazes): looks fell by 5 to 9 %
  and the looks at the maze's outer wall from 0.27 and 0.57 per Section B maze to 0.02 and 0.04, for
  tile count and time. The gain is small; the bound on the planner's memory is the reason.

## Alternatives considered

- **Copy into a 9x9 map when certain.** Needs certainty that the evidence rarely gives; with a finish
  near the entry the planner would have nothing to run on.
- **Add the bridge edge and the corner as evidence.** Fewer placements (9 and 4 at most), but a false
  one gives a wrong proof in 0.3 % of sparse host cases, and it is an assumption nothing else needs.
  A later optimisation if the AVR proves too slow.
- **Treat open edges as inside.** Rejected above.
- **Guess the placement.** A wrong guess fails the run silently.
