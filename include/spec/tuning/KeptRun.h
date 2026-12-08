// ============================================================================
//  spec/tuning/KeptRun.h  --  the speeds of the runs on the kept maps: trial 2, the safe run that
//  verifies the explored path, and trial 3, the fast run (ADR 0038).
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/measurements/Robot.h"
#include "spec/tuning/LineFollow.h"

// ---- The safe and the fast run ------------------------------ <<TBD CALIBRATION>> --
// The safe run is held at the speed the robot has been shown to keep; the two runs are two sets of
// constants so that the fast run can be raised alone. The fast run's map is frozen, so what it
// reads on the way writes nothing (ADR 0038); in the host model 57 of its 60 Section B mazes ran
// clean at 350 mm/s with arcs (ADR 0039). Neither it nor a higher speed has been run on the robot.
constexpr float KEPT_SAFE_SPEED_MM_S = 250.0f;
constexpr float KEPT_SAFE_ACCEL_MM_S2 = 600.0f;
constexpr float KEPT_SAFE_TURN_RATE_DPS = 150.0f;
// The fast run raised from what ran clean on the robot on 2026-12-08 (350 mm/s, 600 mm/s2, pivots
// at 150 deg/s and 600 deg/s2, arcs at 175 mm/s), not yet run at these. The speed is the most the
// robot can stop from within the fast run's wall lead below at this deceleration (101 mm); 1000
// mm/s2 is a tenth of g, well inside the tyres' grip. The pivot's ramp is its own here: every other
// run keeps TURN_ACCEL_DPS2. Back to the old values if a run will not keep to these.
constexpr float KEPT_FAST_SPEED_MM_S = 450.0f; // the straights; the arc below is slower
constexpr float KEPT_FAST_ACCEL_MM_S2 = 1000.0f;
constexpr float KEPT_FAST_TURN_RATE_DPS = 220.0f;
constexpr float KEPT_FAST_TURN_ACCEL_DPS2 = 900.0f;

// The farthest before a tile's centre that the walls ahead are decided. At 250 mm/s and 600 mm/s2
// the robot brakes in 52 mm, past the explore's 50 mm lead. Higher up the lead stops here: in the
// host model a lead as long as the braking distance (87 mm at 350 mm/s, 700 mm/s2) read walls that
// are not there into the map, and the safe run finished fewer mazes than with a short one.
constexpr float KEPT_SAMPLE_LEAD_MAX_MM = 55.0f;
// The fast run's limit: its map is frozen, so a wall read that is not there changes nothing but the
// stop, and a lead as long as the braking distance lets it roll on through a centre or brake in
// time.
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
// The fast run's maze moves (not the line, which keeps the explore's controller) drive with these
// in place of tuning/Motion.h's. On the robot, 2026-12-08, battery full, closed-loop straights in
// the maze held at speed (bench `s`), the duty each wheel ran on:
//     speed mm/s   147  244  340  447
//     left duty    169  243  324  409    = 51 + 0.80 x speed
//     right duty   192  244  342  419    2-6% above the left from 250 up, 14% at 147
// Motion.h's 60 + 1.15 x speed (right x1.2) is 40% above that at these speeds: a straight overshot
// its speed by 75 mm/s and ran 20-25 mm ahead of its profile, so each arc began 11-14 deg late in
// heading and overshot its end by 6-9 deg. Set a little above the fit: a battery running down needs
// more duty for the same speed, and the feedback takes up the rest.
constexpr float KEPT_FAST_FF_PWM_PER_MM_S = 0.85f;
constexpr float KEPT_FAST_FF_FRICTION_DUTY = 55.0f;
// The right wheel's extra is more an offset than a gain: 1.05 fits 250-350 mm/s, runs ~10% short
// at 150 and ~3% over at 450.
constexpr float KEPT_FAST_FF_RIGHT_SCALE = 1.05f;
// An arc's yaw feedforward, derived from the wheels' as Motion.h derives its own (1.27 per deg/s).
// [ROBOT, ESTIMATE] The arcs of 2026-12-08 at 1.71 needed ~1.4 per deg/s, worked back through a
// heading error and integral that were not settled: the arc test (bench `a`) is the measure.
constexpr float KEPT_FAST_FF_PWM_PER_DPS_ROLLING =
    KEPT_FAST_FF_PWM_PER_MM_S * 0.01745329f * (static_cast<float>(TRACK_WIDTH_MM) / 2.0f);

// ---- Corners as arcs, in the fast run ---------------------------------- [HOST MODEL] --
// A corner taken as a circular arc through its tile, without stopping, instead of a stop, a pivot
// and a start (ArcParams, motion/MotionPrimitives.h). Only in the fast run, which drives a map it
// trusts. The arc's outer wheel runs at speed * (1 + half the track / radius) = 323 mm/s. The
// robot has not run any of it, and the yaw feedforward in an arc is derived, not measured: set
// these from the first run on the robot, and turn the arcs off here if it will not keep to them.
// docs/architecture/decisions/0039-corners-as-arcs-in-the-fast-run.md
constexpr bool KEPT_FAST_ARCS = true;
// Through the corner; never above the cruise. 175 mm/s ran clean on the robot (2026-12-08); 225 at
// the 130 mm radius turns at 99 deg/s, the rate of the bench's 175 mm/s arcs at 100 mm (8.5 deg
// off at the end), the outer wheel at 372 mm/s. Not yet run.
constexpr float KEPT_FAST_ARC_SPEED_MM_S = 225.0f;
// 130 mm, half the tile: the robot's 186 mm leave about 30 mm each side in the corridor at any
// radius, and the larger one turns slower for the same speed (run on the robot, 2026-12-08).
constexpr float KEPT_FAST_ARC_RADIUS_MM = 130.0f; // 0 = half the tile pitch
constexpr uint8_t KEPT_FAST_ARC_CHAIN_MAX = 8;    // corners in a row taken as arcs
static_assert(KEPT_FAST_ARC_SPEED_MM_S <= KEPT_FAST_SPEED_MM_S,
              "an arc is taken no faster than the straights");

// ---- The line, in the fast run ---------------------------------------- [HOST MODEL] --
// The fast run's own line values: the speed, whether the distance loop holds it, and a slowdown in
// bends (the share of the speed kept at KEPT_FAST_LINE_SLOWDOWN_ERR_MM of line error). The hold is
// off: by feedforward alone the robot runs the line faster than it is set to (217-221 mm/s from
// 130, 2026-12-08), so holding 130 would slow it. Turn it on together with a speed from a robot
// log.
// docs/architecture/decisions/0040-hold-the-line-speed-in-the-fast-run.md
constexpr bool KEPT_FAST_LINE_HOLD_SPEED = false;
constexpr float KEPT_FAST_LINE_SPEED_MM_S = LINE_SPEED_MM_S;
constexpr uint8_t KEPT_FAST_LINE_SLOWDOWN_PCT = 100; // % of the speed kept at the error below
constexpr float KEPT_FAST_LINE_SLOWDOWN_ERR_MM = LINE_SLOWDOWN_ERR_MM;
