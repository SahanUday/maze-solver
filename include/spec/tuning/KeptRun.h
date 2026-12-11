// ============================================================================
//  spec/tuning/KeptRun.h  --  the speeds of the runs on the kept maps: trial 2, the safe run that
//  verifies the explored path, and trial 3, the fast run (ADR 0038).
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/measurements/Robot.h"
#include "spec/tuning/LineFollow.h"
#include "spec/tuning/Motion.h"
#include "spec/tuning/Run.h"

// ---- Where the safe and the fast run begin ------------------------------------ [TUNED] --
// The competition runs the course from the way out of Section A. To test Section B alone on the
// maps kept in the EEPROM, set BEntry, flash, and put the robot on Section B's entry tile facing
// in, the bridge's opening behind it. Only AExit, Line, BEntry or BExplore can begin a kept run
// (resolveRange); any other is refused before the robot moves.
constexpr Part KEPT_RUN_PART_FIRST = Part::AExit;

// ---- The safe and the fast run ------------------------------ <<TBD CALIBRATION>> --
// The safe run is held at a speed the robot has been shown to keep; the fast run, which never
// writes its map (ADR 0038), is raised alone.
constexpr float KEPT_SAFE_SPEED_MM_S = 250.0f;
constexpr float KEPT_SAFE_ACCEL_MM_S2 = 600.0f;
constexpr float KEPT_SAFE_TURN_RATE_DPS = 150.0f;
// The fast run's speeds come in levels, one step up from the last. Raise KEPT_FAST_LEVEL one at a
// time on the robot, and go back one if a run will not keep to the level. The guards below the
// feedforward hold for the level in use: a level the wheels or the wall lead cannot carry does not
// build.
//   0  ran clean on the robot, 2026-12-08
//   1  the first arcs at 225 mm/s; not yet run
//   2  arcs at 300 mm/s: the outer wheel at 497 mm/s, 0.7 m/s2 sideways; not yet run
//   3  600 mm/s straights and 350 mm/s arcs: ran clean on the robot, 9.55 s for Section B
//      (2026-12-09, eased arcs, one wall touch after a left corner)
//   4  650 mm/s straights and 400 mm/s arcs, accelerating at what the robot reaches (1500) and
//      braking at KEPT_FAST_DECEL_MM_S2. Braking asked at 2000, a left corner came out 16 deg over
//      and into the wall (2026-12-09); with arcs at 350 it ran clean in 9.56 s. As here, clean
//      in 8.9 s (arcs averaging 390 mm/s, straights 490; one wall at 96 mm); 9.1 s at 12.6 V
//   5  425 mm/s arcs, accelerating at 1700 (the most the level 4 runs reached). At 700 mm/s and
//      450 mm/s arcs on a full battery (12.6 V) a left corner came out 15 deg over and the robot
//      ran into a wall (2026-12-09). As here, clean in 8.7 s (arcs averaging 417 mm/s)
//   6  450 mm/s arcs with level 5's straights: clean in 8.5 and 8.7 s (2026-12-09), the walls at
//      100 mm at the closest, one touch before the later start above 425 mm/s. Braking at 1200
//      it ran off its line after a double corner (2026-12-09)
//   7  level 6 with 750 mm/s straights: 8.8 s (2026-12-09), no faster than level 6; the robot
//      ran up to 864 mm/s and touched the left wall after the first corner
//   8  level 6 with 700 mm/s straights: 9.0 s (2026-12-09), the robot up to 792 mm/s and at the
//      walls several times
//   9  level 6 accelerating at 2000, with braking at 1100: 8.9 s (2026-12-09), no faster than
//      level 6; the left wheel at the wall in the first corner
//  10  level 6 with 475 mm/s arcs (the later start grows with them: 35 mm): a right-then-left
//      pair came out 17 deg off and stuck (2026-12-09); with that pair at 450
//      (KEPT_FAST_ARC_CHAIN_SPEED_MM_S) clean, but Section B only 0.04 s faster (8.39 s), a wheel
//      near the wall in most corners and one touch after the entry
struct FastLevel {
    float speedMmS;      // straights; stops within the wall lead below
    float accelMmS2;     // along the straights, and out of a corner
    float arcSpeedMmS;   // through a corner taken as an arc
    float turnRateDps;   // pivots
    float turnAccelDps2; // ... and their ramp
};
constexpr FastLevel KEPT_FAST_LEVELS[] = {
    {350.0f, 600.0f, 175.0f, 150.0f, 600.0f},   // 0
    {450.0f, 1000.0f, 225.0f, 220.0f, 900.0f},  // 1
    {500.0f, 1200.0f, 300.0f, 220.0f, 900.0f},  // 2
    {600.0f, 1700.0f, 350.0f, 250.0f, 1000.0f}, // 3
    {650.0f, 1500.0f, 400.0f, 280.0f, 1200.0f}, // 4
    {650.0f, 1700.0f, 425.0f, 280.0f, 1200.0f}, // 5
    {650.0f, 1700.0f, 450.0f, 280.0f, 1200.0f}, // 6
    {750.0f, 1700.0f, 450.0f, 280.0f, 1200.0f}, // 7
    {700.0f, 1700.0f, 450.0f, 280.0f, 1200.0f}, // 8
    {650.0f, 2000.0f, 450.0f, 280.0f, 1200.0f}, // 9
    {650.0f, 1700.0f, 475.0f, 280.0f, 1200.0f}, // 10
};
constexpr uint8_t KEPT_FAST_LEVEL = 6;
static_assert(KEPT_FAST_LEVEL < sizeof(KEPT_FAST_LEVELS) / sizeof(KEPT_FAST_LEVELS[0]),
              "KEPT_FAST_LEVEL must name a level");
constexpr FastLevel KEPT_FAST = KEPT_FAST_LEVELS[KEPT_FAST_LEVEL];
constexpr float KEPT_FAST_SPEED_MM_S = KEPT_FAST.speedMmS;
constexpr float KEPT_FAST_ACCEL_MM_S2 = KEPT_FAST.accelMmS2;
constexpr float KEPT_FAST_TURN_RATE_DPS = KEPT_FAST.turnRateDps;
constexpr float KEPT_FAST_TURN_ACCEL_DPS2 = KEPT_FAST.turnAccelDps2;
// The fast run brakes at what the robot can, not at its acceleration. [MEASURED] Level 3 and 4 runs
// and a 400 mm/s bench arc, 2026-12-09: ~1000 mm/s2 braking against 1500 speeding up; asked for
// 2000, it came into a 400 mm/s corner at 460 and ran into the inside wall.
constexpr float KEPT_FAST_DECEL_MM_S2 = 1000.0f;

// The farthest before a tile's centre that the walls ahead are decided. At 250 mm/s and 600 mm/s2
// the robot brakes in 52 mm, past the explore's 50 mm lead. Higher up the lead stops here: in the
// host model a lead as long as the braking distance (87 mm at 350 mm/s, 700 mm/s2) read walls that
// are not there into the map, and the safe run finished fewer mazes than with a short one.
constexpr float KEPT_SAMPLE_LEAD_MAX_MM = 55.0f;
// The fast run's limit is its braking distance: a wall misread costs a stop, the map is not
// written.
constexpr float KEPT_FAST_SAMPLE_LEAD_MAX_MM = 110.0f;
// The fast run's stops are on its route, known a tile ahead (the map is kept and frozen), so it
// must be able to stop within the lead and the tile after it; a wall the map does not have is a
// mismatch the fast run does not survive anyway.
static_assert(
    KEPT_FAST_SPEED_MM_S * KEPT_FAST_SPEED_MM_S / (2.0f * KEPT_FAST_DECEL_MM_S2) + 2.0f <=
        KEPT_FAST_SAMPLE_LEAD_MAX_MM + static_cast<float>(TILE_PITCH_MM),
    "the fast run must be able to stop on the centre after the one its walls are read at");

// Wall centring gain of the two runs (KP_WALL: 0.1 for the explore). On a Section B entry that
// begins 12 mm off and 4 degrees across the corridor the host model's robot rubbed a wall in 6 of
// 18 runs at 250 mm/s with the explore gain and in 1 with this one; with no offset at all, 2 of 18
// and none. The robot's own entry (2026-12-07, safe run) ran 30 mm off centre for three tiles, the
// left tyre at the wall. At this gain the safe and fast runs of 2026-12-09 ran clean.
constexpr float KEPT_WALL_KP = 0.3f;

// ---- The runs' own control gains -------------------------------- <<TBD CALIBRATION>> --
// The safe and the fast run steer with their own gains, so that each can be tuned without moving
// the explore's (tuning/Motion.h), which ran the course clean. Set to those until the bench arc and
// straight tests (`use`, `g`) give better ones. The line keeps the explore's (lineControl).
constexpr float KEPT_SAFE_KP_TURN = KP_TURN;
constexpr float KEPT_SAFE_KD_TURN = KD_TURN;
constexpr float KEPT_SAFE_KI_TURN_HOLD = KI_TURN_HOLD;
constexpr float KEPT_SAFE_KP_DISTANCE = KP_DISTANCE;
constexpr float KEPT_SAFE_KI_DISTANCE = KI_DISTANCE;
// Bench arcs at 300 mm/s (2026-12-09): kp 4 / kd 0.5 ended 6-13 deg off, 8 / 1 within 5, 12 / 1.5
// within 3 at the end. Ran clean in the maze (the fast runs of 2026-12-09).
constexpr float KEPT_FAST_KP_TURN = 12.0f;
constexpr float KEPT_FAST_KD_TURN = 1.5f;
constexpr float KEPT_FAST_KI_TURN_HOLD = KI_TURN_HOLD;
constexpr float KEPT_FAST_KP_DISTANCE = KP_DISTANCE;
constexpr float KEPT_FAST_KI_DISTANCE = KI_DISTANCE;

// ---- Fast run: the wheels' feedforward --------------------------- [MEASURED] --
// Duty each wheel ran on in the maze (maze moves only, not the line), 2026-12-08, battery full:
//     speed mm/s   147  244  340  447
//     left duty    169  243  324  409    = 51 + 0.80 x speed
//     right duty   192  244  342  419
// tuning/Motion.h's feedforward is 40% above this and made arcs start late. Set a little above the
// fit, for a battery running down.
constexpr float KEPT_FAST_FF_PWM_PER_MM_S = 0.85f;
constexpr float KEPT_FAST_FF_FRICTION_DUTY = 55.0f;
// Fits 250-350 mm/s; ~10% short at 150, ~3% over at 450.
constexpr float KEPT_FAST_FF_RIGHT_SCALE = 1.05f;
// An arc's yaw feedforward: wheel feedforward x half the track. [ROBOT, ESTIMATE] The arcs of
// 2026-12-08 suggest ~1.4 per deg/s (this gives 1.27); the arc test (bench `a`) is the measure.
constexpr float KEPT_FAST_FF_PWM_PER_DPS_ROLLING =
    KEPT_FAST_FF_PWM_PER_MM_S * 0.01745329f * (static_cast<float>(TRACK_WIDTH_MM) / 2.0f);

// ---- Corners as arcs, in the fast run ---------------------------------- [HOST MODEL] --
// Corners rolled through instead of stop, pivot, start (ADR 0039). Turn them off here if the robot
// will not keep to them.
constexpr bool KEPT_FAST_ARCS = true;
constexpr float KEPT_FAST_ARC_SPEED_MM_S = KEPT_FAST.arcSpeedMmS;
// Half the tile: ~30 mm each side of the robot, and the slowest turn (run 2026-12-08).
constexpr float KEPT_FAST_ARC_RADIUS_MM = 130.0f; // 0 = half the tile pitch
// The turn rate eases in over the first 40% of the arc and out over the last, instead of jumping.
// Bench, 2026-12-09, 300 mm/s, set C gains: a plain circle fell 13 deg behind at the entry and
// spun the inner wheel backwards to catch up; 0.25 overturned 12.5 deg at the exit; 0.4 kept within
// 4.7 deg with the inner wheel never reversing (225 mm/s: 4.5 deg). Same end point; 13 mm longer,
// tightest at 83 mm in the middle. 0 = the plain circle. 0.35 at level 6: 8.9 s, no faster, and the
// first corner at the wall (2026-12-09).
constexpr float KEPT_FAST_ARC_RAMP = 0.4f;
// The arc begins this much after the circle's tangent point. Level 3 run, 2026-12-09: after left
// corners the left wall read 92-100 mm against 126 centred (one touch), after right corners the
// right 108-120; the bench's arcs came out 22-26 mm inside at 225 and 300 mm/s. 15 mm kept the
// walls at 104 mm or more up to 425 mm/s arcs (levels 4 and 5); at 450 a right corner came out
// 4 deg over and the right wall read 100, one touch. So above 425 mm/s the start is later by
// 0.4 mm per mm/s: 25 mm at 450.
constexpr float KEPT_FAST_ARC_LATE_BASE_MM = 15.0f;
constexpr float KEPT_FAST_ARC_LATE_FROM_MM_S = 425.0f;
constexpr float KEPT_FAST_ARC_LATE_PER_MM_S = 0.4f;
// coverage-exempt: compile-time arithmetic on tuned numbers, no behaviour a test should pin
constexpr float keptFastArcLateMm(float arcSpeedMmS)
{
    return KEPT_FAST_ARC_LATE_BASE_MM +
           (arcSpeedMmS > KEPT_FAST_ARC_LATE_FROM_MM_S
                ? KEPT_FAST_ARC_LATE_PER_MM_S * (arcSpeedMmS - KEPT_FAST_ARC_LATE_FROM_MM_S)
                : 0.0f);
}
constexpr float KEPT_FAST_ARC_ENTRY_LATE_MM = keptFastArcLateMm(KEPT_FAST_ARC_SPEED_MM_S);
// An arc right after an arc, no full tile between, goes no faster than this. Level 10 (475) came
// out of a right-then-left pair 17 deg off, at the right wall, and stuck (2026-12-09); level 6
// (450) ran such pairs, 14 deg off at worst.
constexpr float KEPT_FAST_ARC_CHAIN_SPEED_MM_S = 450.0f;
constexpr float KEPT_FAST_ARC_CHAIN_LATE_MM = keptFastArcLateMm(KEPT_FAST_ARC_CHAIN_SPEED_MM_S);
// The arc's references are taken this far ahead in time, for the lag of the robot's turn behind
// them. 0 until the bench shows a value (2026-12-09: at 400 mm/s the turn ran on 16 deg past a
// left corner's end).
constexpr float KEPT_FAST_ARC_LEAD_MS = 0.0f;
// From rest, a first corner within two tiles is driven to at the arc's speed, no faster: Section
// B's first corner, from the entry tile, came in wide at levels 6 and above (2026-12-09).
constexpr float KEPT_FAST_ARC_REST_LEG_CAP_MM = 2.0f * static_cast<float>(TILE_PITCH_MM);
// Capped at the arc's 450 the robot still came into it at 528 mm/s (full course, 2026-12-09): it
// runs 8-17% past its reference when it speeds up hard (704 for 650, 864 for 750). So the leg is
// held lower, for the robot to arrive at about the arc's speed.
constexpr float KEPT_FAST_ARC_REST_LEG_SPEED_MM_S = 380.0f;
constexpr uint8_t KEPT_FAST_ARC_CHAIN_MAX = 8; // corners in a row taken as arcs
// The corner before Section B's finish is an arc too: the robot ends on the finish tile a little
// off its middle, which nothing after it needs. Section A's marker tile still takes its last
// corner from rest, so that the side walls can centre the robot for the way out.
constexpr bool KEPT_FAST_ARC_INTO_FINISH = true;
// The same into Section A's marker tile: the robot stopped, pivoted and drove a tile onto it (about
// 1.4 s, full course 2026-12-09); the leg after the arc still stops on the tile's centre, by the
// odometer and the front wall, before the way out. Ran clean (2026-12-09).
constexpr bool KEPT_FAST_ARC_INTO_MARKER = true;

// What the wheels can carry. The fastest wheel, on the straight or the outer one in an arc, leaves
// a twentieth of the duty for the loops to work with (a fifth up to level 3): past it a
// wheel that falls behind has nothing to catch up with, and the arc ends off its path. The speed is
// the feedforward run backwards.
constexpr float KEPT_FAST_DUTY_LIMIT = 0.95f * static_cast<float>(MOTOR_PWM_TOP);
constexpr float KEPT_FAST_WHEEL_MAX_MM_S =
    (KEPT_FAST_DUTY_LIMIT / KEPT_FAST_FF_RIGHT_SCALE - KEPT_FAST_FF_FRICTION_DUTY) /
    KEPT_FAST_FF_PWM_PER_MM_S;
constexpr float KEPT_FAST_ARC_OUTER_MM_S =
    KEPT_FAST_ARC_SPEED_MM_S *
    (1.0f + (static_cast<float>(TRACK_WIDTH_MM) / 2.0f) /
                (KEPT_FAST_ARC_RADIUS_MM > 0.0f ? KEPT_FAST_ARC_RADIUS_MM
                                                : static_cast<float>(TILE_PITCH_MM) / 2.0f));
static_assert(KEPT_FAST_ARC_SPEED_MM_S <= KEPT_FAST_SPEED_MM_S,
              "an arc is taken no faster than the straights");
static_assert(KEPT_FAST_SPEED_MM_S <= KEPT_FAST_WHEEL_MAX_MM_S,
              "the straights are faster than the wheels can hold with duty to spare");
static_assert(KEPT_FAST_ARC_OUTER_MM_S <= KEPT_FAST_WHEEL_MAX_MM_S,
              "the arc's outer wheel is faster than the wheels can hold with duty to spare");

// ---- Off Section A's marker tile, in the fast run ----------------- <<TBD CALIBRATION>> --
// Over the strip and the gap to the line (mission/MarkerExit.h), against 130 mm/s in the other
// runs. 220 is the speed the line itself ran at from a setting of 130 on the arena (217-221 mm/s,
// 2026-12-08), and the line takes over from the speed the robot has.
// 220 ran the course clean (full course, 2026-12-09), and so did 300. At 300 the stretch took
// 0.30 to 1.09 s (2026-12-09): the line is found about 90 mm past Section A's walls every time,
// but where the odometer has marker A's centre moves by up to 180 mm with Section A's corners.
// 450 is the speed the robot comes out of the arc into the marker tile with.
constexpr float KEPT_FAST_APPROACH_SPEED_MM_S = 450.0f;
// Arriving on the marker's tile already facing the way out, the fast run rolls on over it at the
// approach speed instead of stopping on its centre (0.6 s standing, full course 2026-12-09).
constexpr bool KEPT_FAST_ROLL_OFF_MARKER = true;

// ---- The line, in the fast run ---------------------------------------------------- [TUNED] --
// The fast run's own copy of the line's settings, to be raised alone. The first of them are the
// line's own (tuning/LineFollow.h): the speed held, 450 mm/s, slowing only in a sharp bend, which
// is how the fast run drives a line it has no record of.
// docs/architecture/decisions/0041-run-the-line-at-450-mm-s-with-the-speed-held.md
constexpr bool KEPT_FAST_LINE_HOLD_SPEED = LINE_HOLD_SPEED;
constexpr float KEPT_FAST_LINE_SPEED_MM_S = LINE_SPEED_MM_S;
constexpr uint8_t KEPT_FAST_LINE_SLOWDOWN_PCT = LINE_SLOWDOWN_PCT; // kept at the error below
constexpr float KEPT_FAST_LINE_SLOWDOWN_ERR_MM = LINE_SLOWDOWN_ERR_MM;
// The line has four bends where the robot all but stops (16-120 mm/s, full course 2026-12-09); at
// LINE_ACCEL_MM_S2 it then took 1.4 s to be back at speed. 1000 ran clean (2026-12-09); the
// robot reaches 1700 in the maze, and after each bend it still took 0.35 s back to speed: 1500.
// Braking toward a bend is KEPT_FAST_LINE_BEND_DECEL_MM_S2's.
constexpr float KEPT_FAST_LINE_ACCEL_MM_S2 = 1500.0f;
// The line on the wheels as measured, as the maze moves: with the explore's feedforward the robot
// ran about 40 % over its reference there (2026-12-09), so a braking plan in references came late.
constexpr bool KEPT_FAST_LINE_MEASURED_FF = true;
// The bends of the line as the explore or the safe run drove it (motion/LineProfile.h): the speed
// is held to a turn of TURN_DPS in each 60 mm step, no lower than BEND_MIN, and the robot is down
// to it by EARLY_MM before the step, braking at BEND_DECEL; elsewhere it runs at STRAIGHT. The
// fast runs at full line speed (2026-12-09) kept the line through a 22 degree step at 480 mm/s and
// lost it in a 26 degree kink at 650: about 170 deg/s. Without a saved line the fast run keeps
// KEPT_FAST_LINE_SPEED_MM_S everywhere.
// At 170 the S-bend, taken at 600, nearly stopped twice (2026-12-09): 140. With the turn-in
// (STEER_LEAD_MM) it ran the S-bend at 360-400, held by the cap: back to 170.
constexpr float KEPT_FAST_LINE_TURN_DPS = 170.0f;
// 200 at first; with the search at KEPT_FAST_LINE_SEARCH_RATE_DPS the right-angle corner turned in
// 0.3 s, but the robot crawled the 150 mm round it at 110-250 (2026-12-09): 260.
constexpr float KEPT_FAST_LINE_BEND_MIN_MM_S = 260.0f;
constexpr float KEPT_FAST_LINE_BEND_DECEL_MM_S2 = 800.0f;
constexpr float KEPT_FAST_LINE_BEND_AHEAD_MM = 600.0f;
constexpr float KEPT_FAST_LINE_BEND_EARLY_MM = 60.0f;
constexpr float KEPT_FAST_LINE_STRAIGHT_MM_S = 650.0f;
// The near-stops in the bends came at every speed tried (2026-12-09): the follower turns only once
// the array sees the line run off, and its slowdown then cuts the speed. The record's turn over the
// next STEER_LEAD_MM is added to its heading reference, so it turns as the bend begins.
constexpr float KEPT_FAST_LINE_STEER_LEAD_MM = 60.0f;
constexpr float KEPT_FAST_LINE_STEER_MAX_DEG = 30.0f;
// With that the S-bend ran well, but the robot still crept 1.2 s round the right-angle corner
// (2026-12-09): forwardOnly keeps the inner wheel at half the drive, a 200 mm radius at the least,
// so it ran wide until the error let it turn. Where the record turns CORNER_DEG or more over the
// lead (the first kink and that corner, not the S-bend), the robot is told the record's turn rate,
// on the arcs' measured yaw feedforward, and its inner wheel may slow as far as it needs. The ramp
// is on a straight and keeps forwardOnly.
constexpr float KEPT_FAST_LINE_CORNER_DEG = 25.0f;
// What the corner still took 1.2 s for (2026-12-09): the array runs off the line there, and the
// follower stops to search, turning in place at LINE_SEARCH_RATE_DPS (60) through the 70 degrees
// left. The fast run searches at the pivots' sort of rate.
constexpr float KEPT_FAST_LINE_SEARCH_RATE_DPS = 180.0f;
// With that the right-angle corner turned in 0.3 s, but the stretch round it still took 0.9 s
// (2026-12-09): the array runs off the line, the robot searches, creeps back onto it. A corner of
// PLAN_DEG or more within two steps of the saved line (only the right-angle one: 80-86 degrees) is
// driven as one arc instead, begun when the array tells it (the line off to the corner's side by
// PLAN_TRIGGER_ERR_MM, or gone) from PLAN_BEFORE_MM before where the record has it to PLAN_AFTER_MM
// past. The array is IR_ARRAY_FORWARD_OFFSET_MM ahead of the axle: an arc of that radius begun
// then takes the axle round onto the new line, the array over it. That fits a right angle: the
// tangent point of a corner of angle a is RADIUS x tan(a/2) before it, so at 60 degrees the arc
// would begin 36 mm early and at 120 degrees 63 mm late, past the array's half width. Gentler bends
// and curves (under PLAN_DEG in two steps: a radius over ~100 mm) and sharper corners (over
// PLAN_MAX_DEG in all) are the follower's. [ESTIMATE] from the geometry, not run.
constexpr float KEPT_FAST_LINE_PLAN_DEG = 70.0f;
constexpr float KEPT_FAST_LINE_PLAN_MAX_DEG = 110.0f;
constexpr float KEPT_FAST_LINE_PLAN_RADIUS_MM = IR_ARRAY_FORWARD_OFFSET_MM;
constexpr float KEPT_FAST_LINE_PLAN_SPEED_MM_S = 300.0f;
constexpr float KEPT_FAST_LINE_PLAN_BEFORE_MM = 200.0f;
constexpr float KEPT_FAST_LINE_PLAN_AFTER_MM = 80.0f;
// Braked to the arc's speed by PLAN_BEFORE_MM, the robot crept 120 mm at 220-300 before the array
// told the corner (2026-12-09, 20.08 s, the arc itself clean): it meets the corner about 70 mm
// short of where the record has it. Down to that speed by 80 mm before it, the window kept.
constexpr float KEPT_FAST_LINE_PLAN_BRAKE_MM = 80.0f;
constexpr float KEPT_FAST_LINE_PLAN_TRIGGER_ERR_MM = 18.0f;
constexpr float KEPT_FAST_LINE_PLAN_RAMP = 0.2f;
// From the line's end onto Section B's entry tile, against ENTRY_SPEED_MM_S (130): the robot crept
// the last 200 mm for 1.3 s (full course, 2026-12-09). Marker B's frames are still several 10 ms
// samples long at this speed, and a stop from it takes 31 mm at the fast run's braking. 250 ran
// well with the explore's feedforward; 330 with the measured one is about the same real speed.
constexpr float KEPT_FAST_ENTRY_SPEED_MM_S = 330.0f;
// It stopped on marker B, ran past (planned at 1700, braking at 1000) and backed up: 1.1 s on the
// tile (2026-12-09). Where the kept route goes straight on from the entry tile the fast run rolls
// over the marker's middle into Section B's first step instead.
constexpr bool KEPT_FAST_ROLL_INTO_B = true;
