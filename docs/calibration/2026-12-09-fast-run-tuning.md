# The fast run's tuning (2026-12-07 to 2026-12-09)

What was tried on the robot for the values in `include/spec/tuning/KeptRun.h`. The file keeps the value and why
it holds; the runs behind it are here. Times are for Section B unless said otherwise.

## The levels (`KEPT_FAST_LEVELS`)

Level 6 is the default. A level is straights / acceleration / arc speed / pivot rate / pivot acceleration.

| Level | Values (mm/s, mm/s2, mm/s, deg/s, deg/s2) | Result |
|---|---|---|
| 0 | 350, 600, 175, 150, 600 | Ran clean, 2026-12-08 |
| 1 | 450, 1000, 225, 220, 900 | The first arcs at 225 mm/s; not run |
| 2 | 500, 1200, 300, 220, 900 | Arcs at 300 mm/s (outer wheel 497 mm/s, 0.7 m/s2 sideways); not run |
| 3 | 600, 1700, 350, 250, 1000 | Clean, 9.55 s, eased arcs, one wall touch after a left corner |
| 4 | 650, 1500, 400, 280, 1200 | Braking asked at 2000, a left corner came out 16 deg over, into the wall; with arcs at 350 clean in 9.56 s. As listed, clean in 8.9 s (arcs averaging 390 mm/s, straights 490; one wall at 96 mm); 9.1 s at 12.6 V |
| 5 | 650, 1700, 425, 280, 1200 | Accelerating at 1700, the most the level 4 runs reached. At 700 mm/s with 450 mm/s arcs on a full battery (12.6 V) a left corner came out 15 deg over, into a wall. As listed, clean in 8.7 s (arcs averaging 417 mm/s) |
| 6 | 650, 1700, 450, 280, 1200 | Clean in 8.5 and 8.7 s, walls 100 mm at the closest, one touch before the later arc start. Braking at 1200 it ran off its line after a double corner |

Tried and not kept, all on 2026-12-09:

| Tried | Result |
|---|---|
| 750 mm/s straights | 8.8 s, no faster than level 6; ran up to 864 mm/s, touched the left wall after the first corner |
| 700 mm/s straights | 9.0 s; up to 792 mm/s, at the walls several times |
| Accelerating at 2000, braking at 1100 | 8.9 s, no faster; the left wheel at the wall in the first corner |
| 475 mm/s arcs (later start 35 mm) | A right-then-left pair came out 17 deg off and stuck. With the pair held at 450: clean, 8.39 s (0.04 s faster), a wheel near the wall in most corners, one touch after the entry |

## Braking

`KEPT_FAST_DECEL_MM_S2` 1000: level 3 and 4 runs and a 400 mm/s bench arc showed about 1000 mm/s2 braking against
1500 speeding up. Asked for 2000, the robot came into a 400 mm/s corner at 460 and hit the inside wall.

## Arcs

- **Radius 130 mm** (half the tile): about 30 mm each side of the robot, and the slowest turn (2026-12-08).
- **Ramp 0.4**, bench at 300 mm/s: a plain circle fell 13 deg behind at the entry and spun the inner wheel
  backwards; 0.25 overturned 12.5 deg at the exit; 0.4 stayed within 4.7 deg, inner wheel never reversing
  (225 mm/s: 4.5 deg). 13 mm longer than the circle, tightest at 83 mm in the middle. 0.35 at level 6: 8.9 s, no
  faster, the first corner at the wall.
- **Late start.** Level 3: after left corners the left wall read 92-100 mm (126 centred, one touch), after right
  corners the right 108-120; bench arcs came out 22-26 mm inside at 225 and 300 mm/s. 15 mm kept the walls at
  104 mm or more up to 425 mm/s arcs (levels 4 and 5). At 450 a right corner came out 4 deg over (right wall 100,
  one touch), so above 425 mm/s the start is later by 0.4 mm per mm/s: 25 mm at 450.
- **Chained arcs** at no more than 450 mm/s: at 475 a right-then-left pair came out 17 deg off and stuck; at 450
  such pairs were 14 deg off at worst.
- **From rest**, the first corner came in wide at level 6 and above from the entry tile. Held at the arc's 450 the
  robot still arrived at 528 (it runs 8-17 % past its reference when speeding up hard: 704 for 650, 864 for 750),
  so that leg is held at 380.
- **Into Section A's marker tile:** stopping, pivoting and driving a tile onto it took about 1.4 s. As an arc it
  ran clean.
- **Bench gains** at 300 mm/s: kp 4 / kd 0.5 ended 6-13 deg off, 8 / 1 within 5, 12 / 1.5 within 3.

## Wheels

Duty each wheel ran on in the maze, 2026-12-08, battery full:

| Speed mm/s | 147 | 244 | 340 | 447 |
|---|---|---|---|---|
| Left duty | 169 | 243 | 324 | 409 |
| Right duty | 192 | 244 | 342 | 419 |

Left fits `51 + 0.80 x speed`. The explore's feedforward (`tuning/Motion.h`) is about 40 % above it, which made
arcs start late.

## Walls and centring

A Section B entry begun 12 mm off and 4 degrees across, in the host model: a wall rubbed in 6 of 18 runs at
250 mm/s with the explore's gain, 1 of 18 with 0.3. On the robot (safe run, 2026-12-07) the explore's gain left it
30 mm off centre for three tiles, the left tyre at the wall. At 0.3 the safe and fast runs of 2026-12-09 were clean.

## Off the marker's tile

The approach to the line ran clean at 220 and 300 mm/s. At 300 the stretch took 0.30 to 1.09 s: the line is found
about 90 mm past Section A's walls every time, but where the odometer has marker A's centre moves by up to 180 mm
with Section A's corners. 450 is the speed the robot comes out of the arc into the marker tile with. Stopping on
the tile when already facing the way out cost 0.6 s.

## The line

- **Acceleration 1500:** after each of four bends where the robot all but stopped (16-120 mm/s) it took 1.4 s to be
  back at speed at `LINE_ACCEL_MM_S2`. 1000 ran clean; the robot reaches 1700 in the maze; at 1000 each bend still
  cost 0.35 s.
- **Measured feedforward:** with the explore's the robot ran about 40 % over its reference, so braking came late.
- **Turn limit 170 deg/s:** at full line speed the line was kept through a 22 degree step at 480 mm/s and lost in a
  26 degree kink at 650. At 170 the S-bend, taken at 600, nearly stopped twice, so 140; with the turn-in it ran
  the S-bend at 360-400, held by the cap, so back to 170.
- **Slowest bend 260:** at 200, with the faster search, the right-angle corner turned in 0.3 s but the robot crawled
  the 150 mm round it at 110-250.
- **Turn-in (steer lead):** near-stops came at every speed tried, because the follower turns only once the array
  sees the line run off.
- **Corner rate:** with the turn-in the S-bend ran well, but the right-angle corner still took 1.2 s: `forwardOnly`
  holds the inner wheel at half the drive, a 200 mm radius at the least.
- **Search rate 180:** at the follower's 60 deg/s the search through the last 70 degrees took 1.2 s.
- **Planned corner:** the stretch round the corner still took 0.9 s searching and creeping back. As one arc it
  turns at about 300 mm/s.
- **Planned corner braking:** braked by 200 mm before it, the robot crept 120 mm at 220-300 (20.08 s run): it meets
  the corner about 70 mm short of where the record has it. Down to speed by 80 mm before it.

## Section B's entry

At 130 mm/s the last 200 mm took 1.3 s. Marker B's frames are still several samples long at 330, and a stop from it
takes 31 mm. Stopping on marker B the robot ran past and backed up, 1.1 s on the tile.

## Raised after the rehearsal (2026-12-11), not yet run

Estimated on the competition line's record, against the 6.0 s the line took:

| Setting | From | To | Estimate |
|---|---|---|---|
| Bend turn limit, deg/s | 170 | 200 | 0.24 s |
| Sharp corner, mm/s | 300 | 350 | 0.12 s |
| Braking into a bend / acceleration out, mm/s2 | 800 / 1500 | 1000 / 1700 | 0.07 s |

Not raised: the line's straights (at 650 the robot already reaches 760 mm/s, near what the wheels can do) and
the entry speed (about 0.1 s, but a route that turns at the entry tile would run further past its stop).
