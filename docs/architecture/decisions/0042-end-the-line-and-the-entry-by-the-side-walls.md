# 0042: Let the side walls end the line and give the entry's stop

- **Status:** Proposed
- **Date:** 2026-12-08

## Context

[0037](0037-end-the-line-on-section-b-floor.md) ends the line on the IR array's view of Section B's floor
and stops on marker B; without the marker the run ends in `NoMarker`. At the higher line speed
([0041](0041-run-the-line-at-450-mm-s-with-the-speed-held.md)) a run at 400 mm/s missed the marker. The
line also leads in off the tile's middle (two safe runs caught the left wall) and at whatever angle its last
swing left (64-98 degrees against a square 90).

## Decision

This changes what 0037 does when the IR array does not tell the end or the marker; the marker still
decides the stop when it is told.

- **The walls end the line.** From `ENTRY_WALLS_ARM_MM` (500 mm) into the line, both side walls heard over
  60 mm, with no line under the array, hand over to `BEntry`.
- **The walls give the stop** when no marker is told: `ENTRY_WALLS_TO_CENTRE_MM` (180 mm) past where both
  were first heard, less `ENTRY_WALLS_LAG_S` (0.045 s) of travel at the speed then, because the side
  sensors report late. Without marker or walls the run still ends in `NoMarker`.
- **The drive in is square**: along the maze direction (Section A's North or a quarter turn from it)
  nearest the line's last heading, unless that is more than 35 degrees away. Section B's map takes the
  same direction as North.
- **It centres between the walls** from the first white under the array, or once the walls are sure.

## Consequences

- A missed marker no longer ends the run, but a map can now begin from a stop that is less exact than the
  marker's.
- On the robot a flat 190 mm stopped 65 mm past the centre arriving at about 560 mm/s, 125 mm stopped
  20-40 mm short, and 155 mm stopped on it. The four runs at 450 mm/s used the flat 155 mm. **The
  speed-corrected 180 mm - 0.045 s has not run on the robot.**
- Squaring relies on the gyro's heading from the start of the run; after a whole Section A it has not been
  tried on the robot.

## Alternatives considered

- **Slow the whole line so the marker is always seen**: the ramp needs the speed.
- **Stop on the front wall**: the entry tile need not have one.
