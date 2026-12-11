// ============================================================================
//  spec/tuning/KeptRun.h  --  the speeds of the runs on the kept maps: trial 2, the safe run that
//  verifies the explored path, and trial 3, the fast run (ADR 0038). The runs on the robot behind
//  these values: docs/calibration/2026-12-09-fast-run-tuning.md.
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

// ---- The safe and the fast run ----------------------------------- [TUNED] --
// The safe run is held at a speed the robot has been shown to keep; the fast run, which never
// writes its map (ADR 0038), is raised alone.
constexpr float KEPT_SAFE_SPEED_MM_S = 250.0f;
constexpr float KEPT_SAFE_ACCEL_MM_S2 = 600.0f;
constexpr float KEPT_SAFE_TURN_RATE_DPS = 150.0f;
// The fast run's speeds come in levels, one step up from the last. Level 6 ran clean (2026-12-09);
// going faster on the straights or in the arcs gained nothing or hit a wall. Go back one if a run
// will not keep to the level. A level the wheels or the wall lead cannot carry does not build.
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
};
constexpr uint8_t KEPT_FAST_LEVEL = 6;
static_assert(KEPT_FAST_LEVEL < sizeof(KEPT_FAST_LEVELS) / sizeof(KEPT_FAST_LEVELS[0]),
              "KEPT_FAST_LEVEL must name a level");
constexpr FastLevel KEPT_FAST = KEPT_FAST_LEVELS[KEPT_FAST_LEVEL];
constexpr float KEPT_FAST_SPEED_MM_S = KEPT_FAST.speedMmS;
constexpr float KEPT_FAST_ACCEL_MM_S2 = KEPT_FAST.accelMmS2;
constexpr float KEPT_FAST_TURN_RATE_DPS = KEPT_FAST.turnRateDps;
constexpr float KEPT_FAST_TURN_ACCEL_DPS2 = KEPT_FAST.turnAccelDps2;
// The fast run brakes at what the robot can, not at its acceleration. [MEASURED] ~1000 mm/s2.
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

// Wall centring gain of the two runs (KP_WALL: 0.1 for the explore, which left the robot 30 mm off
// centre after Section B's entry).
constexpr float KEPT_WALL_KP = 0.3f;

// ---- The runs' own control gains --------------------------------- [TUNED] --
// The safe and the fast run steer with their own gains, so that each can be tuned without moving
// the explore's (tuning/Motion.h), which ran the course clean. Set to those until the bench arc and
// straight tests (`use`, `g`) give better ones. The line keeps the explore's (lineControl).
constexpr float KEPT_SAFE_KP_TURN = KP_TURN;
constexpr float KEPT_SAFE_KD_TURN = KD_TURN;
constexpr float KEPT_SAFE_KI_TURN_HOLD = KI_TURN_HOLD;
constexpr float KEPT_SAFE_KP_DISTANCE = KP_DISTANCE;
constexpr float KEPT_SAFE_KI_DISTANCE = KI_DISTANCE;
// From the bench arcs at 300 mm/s; ran clean in the maze. Arcs faster than that were not benched.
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
// The turn rate eases in over this share of the arc and out over the last, instead of jumping
// (0 = a plain circle, which fell behind at the entry).
constexpr float KEPT_FAST_ARC_RAMP = 0.4f;
// The arc begins this much after the circle's tangent point, or the robot comes out on the inside
// of the corner. Later still above LATE_FROM.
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
// An arc right after an arc, no full tile between, goes no faster than this: at 475 the pair stuck.
// It does nothing while the level's arcs are no faster; it is what keeps a faster level safe.
constexpr float KEPT_FAST_ARC_CHAIN_SPEED_MM_S = 450.0f;
constexpr float KEPT_FAST_ARC_CHAIN_LATE_MM = keptFastArcLateMm(KEPT_FAST_ARC_CHAIN_SPEED_MM_S);
// From rest, a first corner within two tiles is driven to no faster than the arc, or it comes in
// wide. A longer leg is not held.
constexpr float KEPT_FAST_ARC_REST_LEG_CAP_MM = 2.0f * static_cast<float>(TILE_PITCH_MM);
// ... and lower than the arc's speed, as the robot runs 8-17 % past its reference speeding up.
constexpr float KEPT_FAST_ARC_REST_LEG_SPEED_MM_S = 380.0f;
constexpr uint8_t KEPT_FAST_ARC_CHAIN_MAX = 8; // corners in a row taken as arcs
// The corner before Section B's finish is an arc too: the robot ends on the finish tile a little
// off its middle, which nothing after it needs. Section A's marker tile still takes its last
// corner from rest, so that the side walls can centre the robot for the way out.
constexpr bool KEPT_FAST_ARC_INTO_FINISH = true;
// The same into Section A's marker tile (saves about 1.4 s); the leg after the arc still stops on
// the tile's centre, by the odometer and the front wall, before the way out.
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

// ---- Off Section A's marker tile, in the fast run ---------------- [TUNED] --
// Over the strip and the gap to the line (mission/MarkerExit.h), against 130 mm/s in the other
// runs: the speed the robot comes out of the arc into the marker tile with.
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
// Back to speed after a bend.
constexpr float KEPT_FAST_LINE_ACCEL_MM_S2 = 1700.0f; // what the robot reached in the maze
// The line on the wheels as measured, as the maze moves: with the explore's feedforward the robot
// runs about 40 % over its reference, so a braking plan came late.
constexpr bool KEPT_FAST_LINE_MEASURED_FF = true;
// The bends of the line as the explore or the safe run drove it (motion/LineProfile.h): the speed
// is held to a turn of TURN_DPS in each 60 mm step, no lower than BEND_MIN, and the robot is down
// to it by EARLY_MM before the step, braking at BEND_DECEL; elsewhere it runs at STRAIGHT. Without
// a saved line the fast run keeps KEPT_FAST_LINE_SPEED_MM_S everywhere.
// [ESTIMATE] 200 is not yet run (170 ran): back to 170 if the line is lost in a bend.
constexpr float KEPT_FAST_LINE_TURN_DPS = 200.0f;
// Slower than this the robot crawls round the corner.
constexpr float KEPT_FAST_LINE_BEND_MIN_MM_S = 260.0f;
// What the robot brakes at in the maze. [ESTIMATE] on the line: back to 800 if it overshoots a
// bend.
constexpr float KEPT_FAST_LINE_BEND_DECEL_MM_S2 = 1000.0f;
constexpr float KEPT_FAST_LINE_BEND_AHEAD_MM = 600.0f;
constexpr float KEPT_FAST_LINE_BEND_EARLY_MM = 60.0f;
constexpr float KEPT_FAST_LINE_STRAIGHT_MM_S = 650.0f;
// The follower turns only once the array sees the line run off. The record's turn over the next
// STEER_LEAD_MM is added to its heading reference, so it turns as the bend begins.
constexpr float KEPT_FAST_LINE_STEER_LEAD_MM = 60.0f;
constexpr float KEPT_FAST_LINE_STEER_MAX_DEG = 30.0f;
// Where the record turns CORNER_DEG or more over the lead, the robot is told the record's turn
// rate, and its inner wheel may slow as far as it needs.
constexpr float KEPT_FAST_LINE_CORNER_DEG = 25.0f;
// The array can run off the line in a corner: the search turns at about the pivots' rate.
constexpr float KEPT_FAST_LINE_SEARCH_RATE_DPS = 180.0f;
// A corner of PLAN_DEG or more within two steps of the saved line is driven as one arc, begun when
// the array tells it (the line off to the corner's side by PLAN_TRIGGER_ERR_MM, or gone) from
// PLAN_BEFORE_MM before where the record has it to PLAN_AFTER_MM past. The array is
// IR_ARRAY_FORWARD_OFFSET_MM ahead of the axle: an arc of that radius begun then takes the axle
// round onto the new line. That fits a right angle: the tangent point of a corner of angle a is
// RADIUS x tan(a/2) before it. Gentler bends (a radius over ~100 mm) and sharper corners (over
// PLAN_MAX_DEG in all) are the follower's. [ESTIMATE] from the geometry, not run.
constexpr float KEPT_FAST_LINE_PLAN_DEG = 70.0f;
constexpr float KEPT_FAST_LINE_PLAN_MAX_DEG = 110.0f;
constexpr float KEPT_FAST_LINE_PLAN_RADIUS_MM = IR_ARRAY_FORWARD_OFFSET_MM;
// [ESTIMATE] 350 is not yet run (300 ran): back to 300 if the sharp corner is missed.
constexpr float KEPT_FAST_LINE_PLAN_SPEED_MM_S = 350.0f;
constexpr float KEPT_FAST_LINE_PLAN_BEFORE_MM = 200.0f;
constexpr float KEPT_FAST_LINE_PLAN_AFTER_MM = 80.0f;
// Down to the arc's speed by this far before the recorded corner, which the robot meets short.
constexpr float KEPT_FAST_LINE_PLAN_BRAKE_MM = 80.0f;
constexpr float KEPT_FAST_LINE_PLAN_TRIGGER_ERR_MM = 18.0f;
constexpr float KEPT_FAST_LINE_PLAN_RAMP = 0.2f;
// From the line's end onto Section B's entry tile (ENTRY_SPEED_MM_S: 130). Marker B's frames are
// still several samples long at this speed, and a stop from it takes 31 mm.
constexpr float KEPT_FAST_ENTRY_SPEED_MM_S = 330.0f;
// Where the kept route goes straight on from the entry tile the fast run rolls over the marker's
// middle into Section B's first step instead of stopping on it (1.1 s).
constexpr bool KEPT_FAST_ROLL_INTO_B = true;
