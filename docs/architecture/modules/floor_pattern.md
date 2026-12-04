# floor_pattern

What the IR array sees as the robot drives: the approach marker and the gap before the ramp on the way
out of Section A's maze, and the white of Section B's finish tile. Pure logic in `include/sense/FloorPattern.h`, tested by `test/unit/test_floor_pattern/`. It sits on the
line view ([line_view](line_view.md)) and takes the odometer position of the array's sensing line.

## Interface

- `classifyFloor(view, raw, airCounts, airChannels)` - one sweep to `Black`, `White`, `Air` or `Mixed`.
  `Air` means nothing is under the array: at least `airChannels` channels read `airCounts` or more.
- `floorPatternStep(f, seen, distMm, params, centreMm)` - feed one sweep per tick; returns `PatternEvent::None`,
  `Marker` (with `centreMm`, the middle of the marker's black box) or `Gap`.
- `floorPatternMarkerUnderWay(f, params, tellByMm)` - the marker is being crossed and not yet told
  (near frame done; the array on the box, or on a far frame too short), and `tellByMm`, where on the
  array's line it is told at the latest: for a move that would end short of the telling to go on.
- `floorRunStep(r, want, seen, distMm, glitchMm)` - feed one sweep to a `FloorRun`; returns how far the
  array has run over the class `want` without a break, 0 off it. `floorRunReset(r)` forgets it. The line
  follower counts black with one where the board ends ([line_follow](line_follow.md)).
- `airAsBlack(cls)` - `Air` read as `Black`: Section B's floor reads as high as air on the robot
  (1020-1023), so the line's end and marker B take air for the floor
  ([0037](../decisions/0037-end-the-line-on-section-b-floor.md)).
- `whiteRunStep(r, seen, distMm, glitchMm)` - the same for white (`WhiteRun` is a `FloorRun`).
  Perception keeps one (`Perception::whiteRunMm`) and Section B's finish detector reads it
  ([section_b](section_b.md)). `whiteRunReset(r)` forgets it.
- `PatternParams` - the frame and centre windows, the minimum gap, and the glitch length. Values in
  `spec/tuning/FloorPattern.h`: the windows of each marker (`MARKER_A_FRAME_MIN/MAX_MM`,
  `MARKER_A_CENTRE_MIN/MAX_MM`; marker B has its own set), `GAP_MIN_MM`, `FLOOR_GLITCH_MM`,
  `IR_AIR_COUNTS`, `IR_AIR_CHANNELS`. The marker sizes the windows surround: `spec/measurements/Arena.h`.

## How it works

The marker is a white frame around a black box, so crossing it gives **white, black, white** (measured:
about 36, 118 and 37 mm). The detector keeps the runs of each class along the path (the last three finished
and the one in progress). It reports a marker as soon as the far white frame has reached its minimum width and
the two runs before it match: a black box of the right size, preceded by a white frame of the right size. The
event carries the middle of the black box. A long white run (the START tile) never matches, because each
frame has to be 25 to 55 mm.

A change shorter than `glitchMm` is noise and does not start a new run. A `Mixed` sweep (an edge, or the line
on the ramp) never changes the run in progress, so a robot crossing at an angle is not fooled.

The gap is air for at least `gapMinMm`, reported once per run. The array reads 1016 to 1023 on every channel
over the gap. The black floor reads 976 to 1013 and the black tape up to 1023 on the few channels it covers, so
air needs most of the array saturated at once; the margin is a few counts.

**The white run** starts on the first White sweep and grows with the odometer. Any other class, Mixed
included, is a break; one shorter than `glitchMm` of travel (`FINISH_GLITCH_MM`, 10 mm), either way, is
bridged and the run goes on, a longer one ends it. While a break is pending the run reports the white up to
it. Backing up shortens the run; behind where the white began, it ends. A turn in place does not move
the odometer, so it neither grows nor ends the run. The finish tile gives about 215 mm of white; marker
B's frames 36.5 mm each, split by its black box ([0026](../decisions/0026-finish-on-a-long-white-run.md)).

## Invariants

- Both events fire once per run of the class that produced them.
- `centreMm` is in the same coordinates as `distMm`.
- `airCounts == 0` turns `Air` off.
- The white run is 0 whenever the run is off, and never negative.

## Status

Host tests (20) with the proportions measured on the robot (white 36-42, black 116-119, white 37-41
mm). `PatternParams::farFrameMinMm` lets the far frame count at 12 mm: the array is 86 mm ahead of
the axle, so a robot stopping on the tile's centre has only ~27 mm of it. The marker exit
([marker_exit](marker_exit.md)) feeds `Marker`; `Gap` and `BridgeHandover` (in `MarkerExit.h`) take the
mission from the approach to the line follower; `floorPatternMarkerUnderWay` carries a step on to the telling and
`floorPatternMarkerPending` accepts a marker the robot stopped a little short of. The gap detection's margin is a few counts, measured on one
floor and one lighting.

The white run: host tests (6) on the finish tile as measured (tape edge, one Mixed sweep, 215 mm of
white), marker frames at the longest their window allows, bridged and ending breaks, Mixed and air as
breaks, and backing up. The readings it rests on: 2026-11-27, one practice tile, the arena's lighting.
