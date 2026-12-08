// ============================================================================
//  spec/tuning/KeptRun.h  --  the speeds of the runs on the kept maps: trial 2, the safe run that
//  verifies the explored path, and trial 3, the fast run (ADR 0038).
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/tuning/LineFollow.h"

// ---- The safe and the fast run ------------------------------ <<TBD CALIBRATION>> --
// The safe run is held at the speed the robot has been shown to keep; the two runs are two sets of
// constants so that the fast run can be raised alone. The fast run's map is frozen, so what it
// reads on the way writes nothing (ADR 0038); in the host model 57 of its 60 Section B mazes ran
// clean at 350 mm/s with arcs (ADR 0039). Neither it nor a higher speed has been run on the robot.
constexpr float KEPT_SAFE_SPEED_MM_S = 250.0f;
constexpr float KEPT_SAFE_ACCEL_MM_S2 = 600.0f;
constexpr float KEPT_SAFE_TURN_RATE_DPS = 150.0f;
constexpr float KEPT_FAST_SPEED_MM_S = 350.0f; // the straights; the arc below is slower
constexpr float KEPT_FAST_ACCEL_MM_S2 = 600.0f;
constexpr float KEPT_FAST_TURN_RATE_DPS = 150.0f;

// The farthest before a tile's centre that the walls ahead are decided. At 250 mm/s and 600 mm/s2
// the robot brakes in 52 mm, past the explore's 50 mm lead. Higher up the lead stops here: in the
// host model a lead as long as the braking distance (87 mm at 350 mm/s, 700 mm/s2) read walls that
// are not there into the map, and the safe run finished fewer mazes than with a short one.
constexpr float KEPT_SAMPLE_LEAD_MAX_MM = 55.0f;
// The fast run's limit: its map is frozen, so a wall read that is not there changes nothing but the
// stop, and a lead as long as the braking distance lets it roll on through a centre or brake in
// time.
constexpr float KEPT_FAST_SAMPLE_LEAD_MAX_MM = 110.0f;

// Wall centring gain of the two runs (KP_WALL: 0.1 for the explore). On a Section B entry that
// begins 12 mm off and 4 degrees across the corridor the host model's robot rubbed a wall in 6 of
// 18 runs at 250 mm/s with the explore gain and in 1 with this one; with no offset at all, 2 of 18
// and none. The robot's own entry (2026-12-07, safe run) ran 30 mm off centre for three tiles, the
// left tyre at the wall. Not yet tried on the robot at this gain.
constexpr float KEPT_WALL_KP = 0.3f;

// ---- Corners as arcs, in the fast run ---------------------------------- [HOST MODEL] --
// A corner taken as a circular arc through its tile, without stopping, instead of a stop, a pivot
// and a start (ArcParams, motion/MotionPrimitives.h). Only in the fast run, which drives a map it
// trusts. The host model's best setting that the motors can plausibly reach: 60 Section B mazes, 57
// clean, 35.8 s on average against 71.4 s (59 clean) for stop and pivot. The arc's outer wheel runs
// at speed * (1 + half the track / radius) = 323 mm/s, about the ceiling worked out from the
// feedforward constants (319 left, 389 right); a faster arc (250 mm/s, 462 mm/s outer) was quicker
// still in the host and is not for the robot. The robot has not run any of it, and the yaw
// feedforward in an arc is derived, not measured (1.71 per deg/s, the pivot's is 1.3): set these
// from the first run on the robot, and turn the arcs off here if it will not keep to them.
// docs/architecture/decisions/0039-corners-as-arcs-in-the-fast-run.md
constexpr bool KEPT_FAST_ARCS = true;
constexpr float KEPT_FAST_ARC_SPEED_MM_S = 175.0f; // through the corner; never above the cruise
constexpr float KEPT_FAST_ARC_RADIUS_MM = 100.0f;  // 0 = half the tile pitch
constexpr uint8_t KEPT_FAST_ARC_CHAIN_MAX = 8;     // corners in a row taken as arcs
static_assert(KEPT_FAST_ARC_SPEED_MM_S <= KEPT_FAST_SPEED_MM_S,
              "an arc is taken no faster than the straights");

// ---- The line, in the fast run ---------------------------------------- [HOST MODEL] --
// On the line the speed is the feedforward's alone (nothing corrects it), and on the robot a
// setting of 130 gave 120-215 mm/s (tuning/LineFollow.h): too loose to raise on purpose. In the
// fast run the distance loop holds it, and the speed may drop in a bend: the straight speed, and
// the share of it kept at KEPT_FAST_LINE_SLOWDOWN_ERR_MM of line error. Left at the line's own 130
// with no slowdown until the robot has logged what it does on the line held; the line was lost at
// 170 (177-215 mm/s) at the first 90-degree bend. Raise the speed from that log, with a slowdown to
// the 130.
constexpr bool KEPT_FAST_LINE_HOLD_SPEED = true;
constexpr float KEPT_FAST_LINE_SPEED_MM_S = LINE_SPEED_MM_S;
constexpr uint8_t KEPT_FAST_LINE_SLOWDOWN_PCT = 100; // % of the speed kept at the error below
constexpr float KEPT_FAST_LINE_SLOWDOWN_ERR_MM = LINE_SLOWDOWN_ERR_MM;
