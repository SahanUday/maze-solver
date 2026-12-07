// ============================================================================
//  spec/tuning/KeptRun.h  --  the speeds of the runs on the kept maps: trial 2, the safe run that
//  verifies the explored path, and trial 3, the fast run (ADR 0038).
// ============================================================================

#pragma once

// ---- The safe and the fast run ------------------------------ <<TBD CALIBRATION>> --
// Host model (explore at 200 mm/s, then a run on its map, 21 Section B mazes): the safe run, which
// reads the walls and corrects the map, went through 20 of 21 at 300 mm/s and not at 350 or more,
// where the wall readings alone changed the map. The fast run writes nothing, so it does not fail
// that way, but is held at the speed the robot has been shown to keep: not run on the robot yet.
constexpr float KEPT_SAFE_SPEED_MM_S = 250.0f;
constexpr float KEPT_SAFE_ACCEL_MM_S2 = 600.0f;
constexpr float KEPT_SAFE_TURN_RATE_DPS = 150.0f;
constexpr float KEPT_FAST_SPEED_MM_S = 250.0f;
constexpr float KEPT_FAST_ACCEL_MM_S2 = 600.0f;
constexpr float KEPT_FAST_TURN_RATE_DPS = 150.0f;

// Wall centring gain of the two runs (KP_WALL: 0.1 for the explore). On a Section B entry that
// begins 12 mm off and 4 degrees across the corridor the host model's robot rubbed a wall in 6 of
// 18 runs at 250 mm/s with the explore gain and in 1 with this one; with no offset at all, 2 of 18
// and none. The robot's own entry (2026-12-07, safe run) ran 30 mm off centre for three tiles, the
// left tyre at the wall. Not yet tried on the robot at this gain.
constexpr float KEPT_WALL_KP = 0.3f;
