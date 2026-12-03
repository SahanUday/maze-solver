# 0033: AProve is the proof, and AExit goes back to the marker

- **Status:** Accepted
- **Date:** 2026-12-03
- **Supersedes:** in [0032](0032-prove-section-a-and-stop-on-the-marker-tile.md), what `AProve` does
  (it explored the rest first and drove back to the marker's tile) and that map A is saved with the
  robot stopped on that tile. The rest of 0032 stands.

## Context

0032 built `AProve` as three things: explore every reachable tile (`wallsOnly`), run the proof, drive
back to the marker's tile. The first run of it on the robot (2026-12-03) showed it: after the marker the
robot went to dead ends the proof had no use for. Section B's `BProve` is the proof alone: it looks only
at the edges that could still shorten the path, and stops at once when none can
([prove](../modules/prove.md)).

[0017](0017-explore-then-prove-then-run-the-proven-path.md) says the robot goes on exploring "only the
tiles that could still give a faster route", and that exploring all of Section A is expensive. The
rules' clock runs from START to FINISH ([0017](0017-explore-then-prove-then-run-the-proven-path.md)), so
all of Section A counts toward the official time. 0032's explore phase was a second way of doing what
`proveStep` does, with an extra loop (`SectionA.h`) around it.

## Decision

**`AProve` is `proveStep`, the loop `BProve` runs**, with the marker's tile as the goal. No explore
phase, no `SectionA` state: `MissionManager::proveA` is a `ProveT<SECTION_A_SIZE_TILES>` as `SectionB`
is one. It ends where the last look left the robot, and at once when nothing can be shorter.

**`AExit` goes back to the marker's tile first**, when the proof left the robot elsewhere: the explorer's
drive-to-tile mode over checked edges (`cellExplorerDriveTo`, `AtTarget`), the same calls the proof
makes, then it turns to the way out and drives on as before. It keeps out of the start tile as `AProve`
does (`proveParams`), so every part of Section A that has the switch gets the same parameters. The
way out is a wall on the map from AExplore, so no route leaves through it.

**Map A is saved where `AProve` ends**, before `AExit` begins, with the robot standing still wherever it
is: a save needs a robot at rest, not on a particular tile. Nothing else about the block or the order
(map B unreadied first) changes.

## Consequences

- A Section A with nothing to prove spends no time after the marker beyond the stand that reads the way
  out: `AProve` ends at once, `AExit` turns and goes.
- A run whose last part is `AProve` ends wherever the proof ended, not on the marker's tile.
- A map A saved after `AProve` may hold tiles never entered; what the stored path needs (the checked
  edges between the start tile and the marker) is there.
- `SectionA.h` is gone; `Prove.h` has two users, and `MissionParams::wallsOnly` no longer touches
  `AProve`.
- The way back is `AExit`'s: a fault there (`TargetUnreachable`, `NoRoute`) is a fault of the exit part.

## Alternatives considered

- **Keep the explore phase, switchable.** A second mode of the same part for no use the proof has.
- **Return to the marker at the end of `AProve`.** It is the same drive, but it makes the proof part
  carry a goal that is the exit's: with the drive in `AExit`, `AProve` is the same loop for both sections.
