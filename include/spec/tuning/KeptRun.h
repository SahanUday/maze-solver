// ============================================================================
// spec/tuning/KeptRun.h  --  the safe and the fast run. Runs behind these values:
// docs/calibration/2026-12-09-fast-run-tuning.md.
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/measurements/Robot.h"
#include "spec/tuning/LineFollow.h"
#include "spec/tuning/Motion.h"
#include "spec/tuning/Run.h"

// ---- Where the safe and the fast run begin ------------------------------------ [TUNED] --
// AExit is the competition setting. Set BEntry to test Section B alone, the robot on its entry
// tile.
constexpr Part KEPT_RUN_PART_FIRST = Part::AExit;

// ---- The safe and the fast run ----------------------------------- [TUNED] --
// The safe run is held at a proven speed; the fast run is raised alone.
constexpr float KEPT_SAFE_SPEED_MM_S = 250.0f;
constexpr float KEPT_SAFE_ACCEL_MM_S2 = 600.0f;
constexpr float KEPT_SAFE_TURN_RATE_DPS = 150.0f;
// Levels, one step up each. Level 6 ran clean (2026-12-09); faster gained nothing or hit a
// wall. Go back one if a run will not keep to it. A level the wheels cannot carry does not
// build.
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

// Walls ahead are decided at most this far before a centre; a longer lead read walls that are
// not there into the map (host model).
constexpr float KEPT_SAMPLE_LEAD_MAX_MM = 55.0f;
// The fast run writes no map, so its lead is limited only by braking.
constexpr float KEPT_FAST_SAMPLE_LEAD_MAX_MM = 110.0f;
// It must be able to stop within the lead and the tile after it.
static_assert(
    KEPT_FAST_SPEED_MM_S * KEPT_FAST_SPEED_MM_S / (2.0f * KEPT_FAST_DECEL_MM_S2) + 2.0f <=
        KEPT_FAST_SAMPLE_LEAD_MAX_MM + static_cast<float>(TILE_PITCH_MM),
    "the fast run must be able to stop on the centre after the one its walls are read at");

// Wall centring gain (the explore's 0.1 left the robot 30 mm off after Section B's entry).
constexpr float KEPT_WALL_KP = 0.3f;

// ---- The runs' own control gains --------------------------------- [TUNED] --
// Separate from the explore's (tuning/Motion.h) so each can be tuned alone.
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
// Measured in the maze (2026-12-08): duty = 51 + 0.80 x mm/s. Set a little above, for a
// battery running down.
constexpr float KEPT_FAST_FF_PWM_PER_MM_S = 0.85f;
constexpr float KEPT_FAST_FF_FRICTION_DUTY = 55.0f;
// Fits 250-350 mm/s.
constexpr float KEPT_FAST_FF_RIGHT_SCALE = 1.05f;
// Wheel feedforward x half the track. [ESTIMATE] The runs suggest ~1.4; bench `a` measures it.
constexpr float KEPT_FAST_FF_PWM_PER_DPS_ROLLING =
    KEPT_FAST_FF_PWM_PER_MM_S * 0.01745329f * (static_cast<float>(TRACK_WIDTH_MM) / 2.0f);

// ---- Corners as arcs, in the fast run ---------------------------------- [HOST MODEL] --
// Rolled through instead of stop, pivot, start. Turn off if the robot will not keep
// to them.
constexpr bool KEPT_FAST_ARCS = true;
constexpr float KEPT_FAST_ARC_SPEED_MM_S = KEPT_FAST.arcSpeedMmS;
// Half the tile: ~30 mm each side of the robot, and the slowest turn (run 2026-12-08).
constexpr float KEPT_FAST_ARC_RADIUS_MM = 130.0f; // 0 = half the tile pitch
// Share of the arc that eases the turn rate in, and out (0 = plain circle).
constexpr float KEPT_FAST_ARC_RAMP = 0.4f;
// Start this late after the tangent point; an arc comes out wider by about as much. [TUNED]
// 12 mm: three fast runs clean with the entries placed by the walls (below); at 25 mm the wheels
// touched the walls (2026-12-14).
constexpr float KEPT_FAST_ARC_LATE_BASE_MM = 2.0f;
constexpr float KEPT_FAST_ARC_LATE_FROM_MM_S = 425.0f;
constexpr float KEPT_FAST_ARC_LATE_PER_MM_S = 0.4f;
constexpr float keptFastArcLateMm(float arcSpeedMmS)
{
    return KEPT_FAST_ARC_LATE_BASE_MM +
           (arcSpeedMmS > KEPT_FAST_ARC_LATE_FROM_MM_S
                ? KEPT_FAST_ARC_LATE_PER_MM_S * (arcSpeedMmS - KEPT_FAST_ARC_LATE_FROM_MM_S)
                : 0.0f);
}
constexpr float KEPT_FAST_ARC_ENTRY_LATE_MM = keptFastArcLateMm(KEPT_FAST_ARC_SPEED_MM_S);
// How far toward the outside an arc comes out, allowed for in the next leg: about the late
// start, less 2 mm. [MEASURED] 12 on average over one fast run's corners (2026-12-14).
// Re-measure if the late start changes.
constexpr float KEPT_FAST_ARC_EXIT_WIDE_MM = 10.0f;
// An arc's entry is placed by the map's wall ahead (ArcParams::fixGateMm): the odometer alone
// began corners 50 mm early to 20 mm late, the same ones in every run; with it, 5 early to 10
// late. [MEASURED] readings on the way in agreed within 10 mm, off walls up to two tiles beyond
// the corner (2026-12-14).
constexpr float KEPT_FAST_ARC_WALL_GATE_MM = 70.0f;
constexpr float KEPT_FAST_ARC_WALL_AGREE_MM = 15.0f;
constexpr float KEPT_FAST_ARC_WALL_SQUARE_DEG = 12.0f;
constexpr uint8_t KEPT_FAST_ARC_WALL_TILES = 2;
constexpr float KEPT_FAST_ARC_WALL_INTO_MM = 35.0f; // the arc has turned about 4 degrees
// Cap for an arc straight after an arc: at 475 the pair stuck.
constexpr float KEPT_FAST_ARC_CHAIN_SPEED_MM_S = 450.0f;
constexpr float KEPT_FAST_ARC_CHAIN_LATE_MM = keptFastArcLateMm(KEPT_FAST_ARC_CHAIN_SPEED_MM_S);
// From rest, a first corner within two tiles is approached no faster than the arc.
constexpr float KEPT_FAST_ARC_REST_LEG_CAP_MM = 2.0f * static_cast<float>(TILE_PITCH_MM);
// ... and lower still, as the robot runs 8-17 % past its reference speeding up.
constexpr float KEPT_FAST_ARC_REST_LEG_SPEED_MM_S = 380.0f;
constexpr uint8_t KEPT_FAST_ARC_CHAIN_MAX = 8; // corners in a row taken as arcs
// Arc into the finish tile too; ending a little off its middle does not matter.
constexpr bool KEPT_FAST_ARC_INTO_FINISH = true;
// Arc into the marker tile too (saves about 1.4 s).
constexpr bool KEPT_FAST_ARC_INTO_MARKER = true;

// The fastest wheel keeps a twentieth of the duty spare for the loops (a fifth up to
// level 3).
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
// Speed over the strip and the gap (130 in the other runs).
constexpr float KEPT_FAST_MARKER_TO_LINE_SPEED_MM_S = 450.0f;
// Already facing the way out, roll over the marker's tile instead of stopping (0.6 s).
constexpr bool KEPT_FAST_ROLL_OFF_MARKER = true;

// ---- The line, in the fast run ---------------------------------------------------- [TUNED] --
// Its own copy of the line settings, to be raised alone.
constexpr bool KEPT_FAST_LINE_HOLD_SPEED = LINE_HOLD_SPEED;
constexpr float KEPT_FAST_LINE_SPEED_MM_S = LINE_SPEED_MM_S;
constexpr uint8_t KEPT_FAST_LINE_SLOWDOWN_PCT = LINE_SLOWDOWN_PCT; // kept at the error below
constexpr float KEPT_FAST_LINE_SLOWDOWN_ERR_MM = LINE_SLOWDOWN_ERR_MM;
// Back to speed after a bend.
constexpr float KEPT_FAST_LINE_ACCEL_MM_S2 = 1700.0f; // what the robot reached in the maze
// The measured feedforward: the explore's runs ~40 % over, so braking came late.
constexpr bool KEPT_FAST_LINE_MEASURED_FF = true;
// The recorded bends (motion/LineProfile.h) hold the turn to TURN_DPS; without a saved line the
// speed is KEPT_FAST_LINE_SPEED_MM_S.
// [ESTIMATE] 200 is not yet run (170 ran): back to 170 if the line is lost in a bend.
constexpr float KEPT_FAST_LINE_TURN_DPS = 200.0f;
// Slower than this the robot crawls round the corner.
constexpr float KEPT_FAST_LINE_BEND_MIN_MM_S = 260.0f;
// [ESTIMATE] on the line: back to 800 if it overshoots a bend.
constexpr float KEPT_FAST_LINE_BEND_DECEL_MM_S2 = 1000.0f;
constexpr float KEPT_FAST_LINE_BEND_AHEAD_MM = 600.0f;
constexpr float KEPT_FAST_LINE_BEND_EARLY_MM = 60.0f;
constexpr float KEPT_FAST_LINE_STRAIGHT_MM_S = 650.0f;
// Turn into a bend this far before the array sees it.
constexpr float KEPT_FAST_LINE_STEER_LEAD_MM = 60.0f;
constexpr float KEPT_FAST_LINE_STEER_MAX_DEG = 30.0f;
// A sharp corner: turn at the record's rate.
constexpr float KEPT_FAST_LINE_CORNER_DEG = 25.0f;
// Search at about the pivots' rate.
constexpr float KEPT_FAST_LINE_SEARCH_RATE_DPS = 180.0f;
// A recorded corner of PLAN_DEG to PLAN_MAX_DEG is driven as one arc, begun when the line runs
// off by PLAN_TRIGGER_ERR_MM or is gone, within PLAN_BEFORE_MM to PLAN_AFTER_MM of it.
// [ESTIMATE] from the geometry, not run.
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
// From the line onto Section B's entry tile, to stop on it (the other runs: 130); stops within
// 31 mm. Rolling through, the arc speed is used.
constexpr float KEPT_FAST_LINE_TO_B_SPEED_MM_S = 330.0f;
// Roll over marker B into Section B when the route goes straight on (1.1 s).
constexpr bool KEPT_FAST_ROLL_INTO_B = true;
