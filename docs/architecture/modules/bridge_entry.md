# bridge_entry

From the line's end onto Section B's entry tile: drive straight on along the line's last heading and
stop on marker B's centre. Pure logic in `include/mission/BridgeEntry.h`, tested closed loop by
`test/integration/test_bridge_in/`. The mission manager runs it as the part `BEntry` when `Line` hands
over ([mission_manager](mission_manager.md), [0037](../decisions/0037-end-the-line-on-section-b-floor.md)).

## Interface

- `BridgeEntryParams` - `speedMmS`, `markerWithinMm` and marker B's `PatternParams`. Values:
  `ENTRY_SPEED_MM_S`, `ENTRY_MARKER_WITHIN_MM` (a tile and a half, `spec/tuning/LineFollow.h`),
  `MARKER_B_*` windows (`spec/tuning/FloorPattern.h`), built by `missionParams()` with
  `markerPattern()`, as marker A's are.
- `bridgeEntryBegin(be, params, fb, floorFromMm, headingDeg)` - `floorFromMm` is the axle's odometer
  when the array met the floor (`LineFollow::floorFromMm`), `headingDeg` the line's last heading.
- `bridgeEntryStep(be, params, plan, perception, dtMs, target)` - `Running`, `Done` (stopped on the
  marker's centre), `NoMarker` (the manager's fault of that name) or `Stuck` (no progress, the
  manager's `StuckStep`). `markerSeen` and `markerCentreMm` say whether and where the marker was told.

## How it works

A `Straight` (`motion/MotionPrimitives.h`) drives on along the line's last heading. On the way the
floor pattern that tells marker A (`floorPatternStep`) reads the array's path (`arrayPosMm`), air taken
for black (`airAsBlack`: Section B's floor reads as high as air). It tells the marker once the far
frame is under the array, with the axle about 15 mm short of the box's middle; the straight's end is
moved onto that middle (`straightRetarget`, never nearer than braking allows), and the robot stops
there. No distance from the board's end to the centre is assumed.

The straight's first end is a give-up line: the array `markerWithinMm` past the board's end. The
marker lies on the tile the board ends on, so it is told well before; a drive that reaches the line
without it ends in `NoMarker`, and Section B's map is not begun from a guessed centre.

## Status

On the robot (2026-12-04) the line ended on the entry tile (after `airAsBlack`), and an earlier
version, which stopped at a distance from the board's end, stopped 35-65 mm short of the marker's
centre: on the team's tile the centre is about 195 mm past the board's end, not the half tile
assumed. The stop on the marker itself has not yet run on the robot. Host-tested on a world shaped
like the team's arena (photos, 2026-12-04), its entry floor reading as air: from every corner and
opening, and with the board's end 110, 125 or 195 mm from the centre, the robot stops 6-8 mm from
the centre; without the marker it ends in `NoMarker`. Marker B's sizes are marker A's until
measured (#54).
