// ============================================================================
//  spec/tuning/KeptRun.h  --  the speeds of the runs on the kept maps: trial 2, the safe run that
//  verifies the explored path, and trial 3, the fast run (ADR 0038).
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/measurements/Robot.h"
#include "spec/tuning/LineFollow.h"

// ---- The safe and the fast run ------------------------------ <<TBD CALIBRATION>> --
// The safe run is held at a speed the robot has been shown to keep; the fast run, which never
// writes its map (ADR 0038), is raised alone.
constexpr float KEPT_SAFE_SPEED_MM_S = 250.0f;
constexpr float KEPT_SAFE_ACCEL_MM_S2 = 600.0f;
constexpr float KEPT_SAFE_TURN_RATE_DPS = 150.0f;
// Robot, 2026-12-08, ran clean: 350 mm/s, 600 mm/s2, pivots 150 deg/s and 600 deg/s2, arcs
// 175 mm/s. The values below are higher and not yet run; go back if a run will not keep to them.
constexpr float KEPT_FAST_SPEED_MM_S = 450.0f; // straights; stops within the wall lead below
constexpr float KEPT_FAST_ACCEL_MM_S2 = 1000.0f;
constexpr float KEPT_FAST_TURN_RATE_DPS = 220.0f;
constexpr float KEPT_FAST_TURN_ACCEL_DPS2 = 900.0f;

// The farthest before a tile's centre that the walls ahead are decided. At 250 mm/s and 600 mm/s2
// the robot brakes in 52 mm, past the explore's 50 mm lead. Higher up the lead stops here: in the
// host model a lead as long as the braking distance (87 mm at 350 mm/s, 700 mm/s2) read walls that
// are not there into the map, and the safe run finished fewer mazes than with a short one.
constexpr float KEPT_SAMPLE_LEAD_MAX_MM = 55.0f;
// The fast run's limit is its braking distance: a wall misread costs a stop, the map is not
// written.
constexpr float KEPT_FAST_SAMPLE_LEAD_MAX_MM = 110.0f;
static_assert(KEPT_FAST_SPEED_MM_S * KEPT_FAST_SPEED_MM_S / (2.0f * KEPT_FAST_ACCEL_MM_S2) + 2.0f <=
                  KEPT_FAST_SAMPLE_LEAD_MAX_MM,
              "the fast run must be able to stop on a centre from where its walls are read");

// Wall centring gain of the two runs (KP_WALL: 0.1 for the explore). On a Section B entry that
// begins 12 mm off and 4 degrees across the corridor the host model's robot rubbed a wall in 6 of
// 18 runs at 250 mm/s with the explore gain and in 1 with this one; with no offset at all, 2 of 18
// and none. The robot's own entry (2026-12-07, safe run) ran 30 mm off centre for three tiles, the
// left tyre at the wall. Not yet tried on the robot at this gain.
constexpr float KEPT_WALL_KP = 0.3f;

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
// 175 ran clean on the robot (2026-12-08); 225 (outer wheel 372 mm/s) is not yet run.
constexpr float KEPT_FAST_ARC_SPEED_MM_S = 225.0f;
// Half the tile: ~30 mm each side of the robot, and the slowest turn (run 2026-12-08).
constexpr float KEPT_FAST_ARC_RADIUS_MM = 130.0f; // 0 = half the tile pitch
constexpr uint8_t KEPT_FAST_ARC_CHAIN_MAX = 8;    // corners in a row taken as arcs
static_assert(KEPT_FAST_ARC_SPEED_MM_S <= KEPT_FAST_SPEED_MM_S,
              "an arc is taken no faster than the straights");

// ---- The line, in the fast run ---------------------------------------------------- [TUNED] --
// The fast run's own copy of the line's settings, to be raised alone. They are the line's own
// (tuning/LineFollow.h): the speed held, 450 mm/s, slowing only in a sharp bend, as run on the
// robot on 2026-12-08. The fast run itself has not been run.
// docs/architecture/decisions/0041-run-the-line-at-450-mm-s-with-the-speed-held.md
constexpr bool KEPT_FAST_LINE_HOLD_SPEED = LINE_HOLD_SPEED;
constexpr float KEPT_FAST_LINE_SPEED_MM_S = LINE_SPEED_MM_S;
constexpr uint8_t KEPT_FAST_LINE_SLOWDOWN_PCT = LINE_SLOWDOWN_PCT; // kept at the error below
constexpr float KEPT_FAST_LINE_SLOWDOWN_ERR_MM = LINE_SLOWDOWN_ERR_MM;
