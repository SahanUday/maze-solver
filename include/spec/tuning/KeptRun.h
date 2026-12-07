// ============================================================================
//  spec/tuning/KeptRun.h  --  the speeds of the runs on the kept maps: trial 2, the safe run that
//  verifies the explored path, and trial 3, the fast run (ADR 0038).
// ============================================================================

#pragma once

// ---- The safe and the fast run ------------------------------ <<TBD CALIBRATION>> --
// Both runs are held at the speed the robot has been shown to keep; they are two sets of constants
// so that the fast run can be raised alone. Neither the fast run nor a higher speed has been run on
// the robot.
constexpr float KEPT_SAFE_SPEED_MM_S = 250.0f;
constexpr float KEPT_SAFE_ACCEL_MM_S2 = 600.0f;
constexpr float KEPT_SAFE_TURN_RATE_DPS = 150.0f;
constexpr float KEPT_FAST_SPEED_MM_S = 250.0f;
constexpr float KEPT_FAST_ACCEL_MM_S2 = 600.0f;
constexpr float KEPT_FAST_TURN_RATE_DPS = 150.0f;

// The farthest before a tile's centre that the walls ahead are decided. At 250 mm/s and 600 mm/s2
// the robot brakes in 52 mm, past the explore's 50 mm lead. Higher up the lead stops here: in the
// host model a lead as long as the braking distance (87 mm at 350 mm/s, 700 mm/s2) read walls that
// are not there into the map, and the safe run finished fewer mazes than with a short one.
constexpr float KEPT_SAMPLE_LEAD_MAX_MM = 55.0f;

// Wall centring gain of the two runs (KP_WALL: 0.1 for the explore). On a Section B entry that
// begins 12 mm off and 4 degrees across the corridor the host model's robot rubbed a wall in 6 of
// 18 runs at 250 mm/s with the explore gain and in 1 with this one; with no offset at all, 2 of 18
// and none. The robot's own entry (2026-12-07, safe run) ran 30 mm off centre for three tiles, the
// left tyre at the wall. Not yet tried on the robot at this gain.
constexpr float KEPT_WALL_KP = 0.3f;
