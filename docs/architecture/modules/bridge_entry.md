# bridge_entry

From the line's end onto Section B's entry tile: drive straight on along the line's last heading and
stop on marker B's centre. Pure logic in `include/mission/BridgeEntry.h`, tested closed loop by
`test/integration/test_bridge_in/`. The mission manager runs it as the part `BEntry` when `Line` hands
over ([mission_manager](mission_manager.md), [0037](../decisions/0037-end-the-line-on-section-b-floor.md)).

## Interface

- `BridgeEntryParams` - `speedMmS`, `markerWithinMm` and `frontStopMm`. Values: `ENTRY_SPEED_MM_S`,
  `ENTRY_MARKER_WITHIN_MM` (a tile and a half) and `ENTRY_FRONT_STOP_MM` (`spec/tuning/LineFollow.h`).
  The marker has no parameters of its own: it is marker A's design and is told with
  `MissionParams::pattern`.
- `bridgeEntryWatch(be, pattern, perception)` - one tick of the watch for the marker; true once told.
  The manager runs it through `Line` (not while the follower pivots in a search) and `bridgeEntryStep`
  runs it after.
- `bridgeEntryBegin(be, params, fb, floorFromMm, headingDeg)` - `floorFromMm` is the axle's odometer
  when the array met the floor (`LineFollow::floorFromMm`), `headingDeg` the line's last heading. It
  keeps what the watch has seen.
- `bridgeEntryStep(be, params, pattern, plan, perception, dtMs, target)` - `Running`, `Done` (stopped on the
  marker's centre), `NoMarker` (the manager's fault of that name) or `Stuck` (no progress, the
  manager's `StuckStep`). `markerSeen` and `markerCentreMm` say whether and where the marker was told.

## How it works

A `Straight` (`motion/MotionPrimitives.h`) drives on along the line's last heading. The floor pattern
that tells marker A (`floorPatternStep`) reads the array's path (`arrayPosMm`), air taken for black
(`airAsBlack`: Section B's floor reads as high as air). It is watched from the line on, so a frame
crossed before the hand-over is not lost: where the board ends close to the frame, the end is told
only in the box. The marker is told once the far frame is under the array, with the axle about 15 mm
short of the box's middle; the straight's end is moved onto that middle (`straightRetarget`, never
nearer than braking allows), and the robot stops there. No distance from the board's end to the
centre is assumed.

Until the marker is told, a wall ahead brings the straight's end nearer, never farther: to where the
front reads `ENTRY_FRONT_STOP_MM`, 20 mm past a tile's centre.

The straight's first end is a give-up line: the array `markerWithinMm` past the board's end. The
marker lies on the tile the board ends on, so it is told well before; a drive that reaches the line
without it, or stops at a wall ahead, ends in `NoMarker`, and Section B's map is not begun from a guessed centre.

## Status

On the robot (2026-12-04) the line ended on the entry tile (after `airAsBlack`) and two runs from the
bottom of Section A's ramp stopped on marker B; on the team's tile its centre is about 195 mm past the
board's end. The watch from the line on and the stop short of a wall have not run on the robot.
Host-tested on a world shaped like the team's arena (photos, 2026-12-04): from every corner and
opening, and with the board's end 100, 110, 125 or 195 mm from the centre, the robot stops on the
marker; without the marker it ends in `NoMarker` without touching a wall.
