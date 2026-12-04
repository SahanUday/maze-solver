# bridge_entry

From the line's end onto Section B's entry tile: drive straight on along the line's last heading and
stop on the tile's centre. Pure logic in `include/mission/BridgeEntry.h`, tested closed loop by
`test/integration/test_bridge_in/`. The mission manager runs it as the part `BEntry` when `Line` hands
over ([mission_manager](mission_manager.md), [0037](../decisions/0037-end-the-line-on-section-b-floor.md)).

## Interface

- `BridgeEntryParams` - `speedMmS`, `boardToCentreMm`, `markerTrustMm` and marker B's `PatternParams`.
  Values: `ENTRY_SPEED_MM_S`, `ENTRY_MARKER_TRUST_MM` (`spec/tuning/LineFollow.h`),
  `BRIDGE_IN_BOARD_TO_CENTRE_MM` (`spec/measurements/Arena.h`), `MARKER_B_*` windows
  (`spec/tuning/FloorPattern.h`), built by `missionParams()`.
- `bridgeEntryBegin(be, params, fb, floorFromMm, headingDeg)` - `floorFromMm` is the axle's odometer
  when the array met the floor (`LineFollow::floorFromMm`), `headingDeg` the line's last heading.
- `bridgeEntryStep(be, params, plan, perception, dtMs, target)` - `Running`, `Done` (stopped on the
  centre) or `Stuck` (no progress, the manager's `StuckStep`). `markerSeen` / `markerUsed` say whether
  marker B was told and whether the stop was moved onto it.

## How it works

The array was over the board's end when it first read the floor, so the tile's centre lies
`IR_ARRAY_FORWARD_OFFSET_MM + boardToCentreMm` past the axle's odometer at that moment. A `Straight`
(`motion/MotionPrimitives.h`) drives there. On the way the floor pattern reads the array's path
(`arrayPosMm`); when it tells marker B, the middle of its black box is the tile's centre, and the
straight is retargeted onto it (`straightRetarget`, never nearer than braking allows) if it lies
within `markerTrustMm` of the first estimate. A marker that is not seen, or far off, leaves the
estimate.

## Status

Host-tested only, on a world shaped like the team's arena (photos, 2026-12-04): from every corner and
opening the robot stops 9-11 mm from the centre on the marker, under 30 mm without it. Not run on the
robot; every value it uses is a stand-in until measured (#54).
