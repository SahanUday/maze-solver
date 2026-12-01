# 0026: Tell Section B's finish by a long run of white under the IR array

- **Status:** Accepted
- **Date:** 2026-11-27

## Context

Section B ends on a finish tile: a white square on a tile, edged with black tape. The robot has to stop
on it, and the proof of the shortest path ([0017](0017-explore-then-prove-then-run-the-proven-path.md))
starts from it. Where the finish is placed changes from run to run (the team was told it can move on
competition day), so the robot cannot know it in advance; it can only see it.

Until now nothing told the finish: `MissionParams::finish` was empty, and Section B on the robot explored
every reachable tile and proved nothing. The host tests used the world's own knowledge of where the tile
was. The team held this back until the real tile had been read on the robot.

Readings on the robot (2026-11-27, bench firmware, a 500 mm straight at 150 mm/s over the practice
finish tile and back, in the arena's lighting, which the competition keeps):

| Floor | IR counts, 8 channels | Floor class |
|---|---|---|
| Maze floor and the tile's black tape | 990-1011 | Black |
| The finish's white | 705-880 | White on every sweep inside it; one Mixed sweep at its edge |

The white edge was found within about 7 mm driving in and backing out. By ruler, the white is 215 mm
along a side, so the tape edge is about 17 mm.

What else is white in Section B: marker B's frames, 36.5 mm each (measured on marker A, the same
design), on the entry tile, around a 118 mm black box; and the white line board outside the maze, which
the robot leaves before Section B's exploring begins. The explorer asks the finish only while stepping
in `BExplore`, and must be told before the step decides its tile, 50 mm before the centre
(`WALL_SAMPLE_LEAD_MM`, after a 30 mm window); told later, it runs on and stops a tile too far.

## Decision

Perception keeps one more number every tick: how far the array has run over white without a break
(`Perception::whiteRunMm`, from `WhiteRun` in `sense/FloorPattern.h`). The length is along the
odometer, so a turn in place adds nothing; backing up shortens it. A break of any other class, Mixed
included, ends the run after `FINISH_GLITCH_MM` (10 mm) of travel; a shorter one is bridged.

The finish is told when that run reaches `FINISH_WHITE_MIN_MM` (80 mm): `finishOnWhite()` in
`FinishSource.h`, which `missionParams()` plugs in. Nothing about where the tile is.

80 mm sits between what must not trigger and what must be in time, both checked at compile time in
`spec/tuning/FloorPattern.h`:

- At least the longest marker frame its window allows (55 mm) plus a bridged break: a marker is never
  a finish.
- At most what still tells the finish before the step decides: the white begins 107.5 mm before the
  tile's centre under the array, which is 86 mm ahead of the axle, so the rule is met with the axle
  about 113 mm before the centre, 33 mm before the wall sampling starts.

## Consequences

- Section B runs on the robot as one stretch, `BEntry` to `BProve`: it explores until it stops on the
  finish, then proves the path.
- The host world draws the finish as the real one: a 215 mm white square inside its tape edge, at the
  measured counts (`test/model/Infrared.h`). The Section B tests now find it with the robot's own
  detector, from the simulated readings, not from the world's knowledge of where it is.
- The detector needs a line calibration; without one the run is walls-only and is refused before any
  Section B part, as before.
- One more float and a small struct in the perceiver: 26 bytes of RAM on the Mega.
- Any white run as long as 80 mm inside Section B's maze would be taken for the finish. None is known on
  the course; a white sign on the floor would have to be shorter than that along the path.

## Alternatives considered

- **Whole-tile white (every sweep white across most of the tile).** Needs the robot well into the
  tile, too late for the step's decision 50 mm before the centre.
- **A pattern like the marker's (black edge, white, black edge).** The far edge comes after the centre,
  so it is also too late, and the tape edge reads like the floor, so it adds nothing.
- **A longer rule (100 to 140 mm).** Still in time, with less margin; nothing on the course needs it.
- **The finish's position, set before the run.** It moves between runs; the robot has to see it.
