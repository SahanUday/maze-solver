# Side sonars and the maze, 2026-11-30

The team's hand-built maze measured, and the side sonars measured against it, on the robot with the
bench firmware (`env:bench`, branch `feat/bench-firmware`). Values: `spec/measurements/Arena.h` and
`spec/measurements/Robot.h`.

## The maze (by ruler, 2026-11-27)

| What | Measured |
|---|---|
| Wall board | 8-10 mm thick (9 used) |
| Corridor, inside face to inside face | 245-258 mm, not the same everywhere |
| Tile pitch, centre to centre (corridor + one wall) | 254-267 mm |

The rules' 250 mm pitch does not hold for this maze, and a ruler on a corridor is only good to a few
millimetres.

## Side sonar offsets

The offsets add the distance from the sensor's face to the robot's centreline. The first ones (35 left,
47 right, 2026-10-14) came from walls placed by hand.

A ruler between a tyre and a wall was not good enough (two positions gave corridors of 256 and 266 mm
in one place). So each tyre was put against its wall in turn, the robot square to the corridor: that
wall is then 93 mm from the centreline (tyres 186 mm across, CAD), the other the corridor (255 mm)
less 93. Four-second means at 100 Hz, robot still:

| Position | Left reads | Left true | Right reads | Right true |
|---|---|---|---|---|
| Left tyre on the wall | 93.4 | 93 | 150.9 | 162 |
| Right tyre on the wall | 151.0 | 162 | 86.5 | 93 |

The error is not a constant: it is about 0 close to the wall and 11 mm at 160 mm on the left, and 6 to
11 on the right. Half way between (a centred robot, 127.5 mm a side), the old offsets read 122.2 left
and 118.7 right. The offsets are set right there, where the steering aims: left 40 (was 35), right 56
(was 47). Toward either wall the readings stay up to ~6 mm out.

## A side wall's end

Driven straight at 150 mm/s past a one-tile gap in the left wall, the left sonar logged every 20 ms:

| | Odometer, last reading before | First reading after | Edge (half way) |
|---|---|---|---|
| The wall ends | 117.7 mm (122) | 126.1 mm (639) | 121.9 mm |
| The next wall begins | 370.4 mm (639) | 379.4 mm (126) | 374.9 mm |

No reading fell between wall and open. The two edges are 253 mm apart: the gap itself (one corridor,
245-258 mm). So the sonar loses a wall where it ends and finds the next where it begins; the beam does
not reach past either end by any amount the readings (~9 mm apart) can show.

Where the sonars sit ahead of the axle comes from the CAD (top view): the cans 40 and 65 mm ahead, 50
used. The drive put the edge about 43 mm ahead of the axle, but its distance to the wall's end came
from a photo (±15 mm), so 50 stands.
