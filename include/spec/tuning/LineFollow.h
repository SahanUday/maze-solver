// ============================================================================
// spec/tuning/LineFollow.h  --  line following, the line's end onto Section B's floor and the
// drive onto the entry tile.
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/measurements/Arena.h"
#include "spec/tuning/WallFollow.h"

// ---- Line following --------------------------------------------- [TUNED] --
// The heading offset on the current heading swings with P alone; D damps it. 0.9 / 0.3 held the
// line best (2026-12-08).
constexpr float KP_LINE = 0.9f;
constexpr float KD_LINE = 0.3f;
constexpr float LINE_STEER_MAX_DEG = 25.0f;    // clamp on the heading offset the line may command
constexpr uint8_t LINE_SLOWDOWN_PCT = 43;      // speed kept at the largest line error (0..100)
constexpr float LINE_SLOWDOWN_ERR_MM = 28.0f;  // line error at which that slowdown is reached
constexpr float LINE_SLOWDOWN_FROM_MM = 20.0f; // full speed up to this error
constexpr float LINE_CORNER_ERR_MM = 22.0f;    // a sharp corner from here
// 450 gets over the bump at the foot of the ramp; at 200-275 it stuck.
constexpr float LINE_SPEED_MM_S = 450.0f;  // cruise speed on the line
constexpr float LINE_ACCEL_MM_S2 = 500.0f; // its acceleration
// Off the marker's tile onto the line: slow.
constexpr float MARKER_TO_LINE_SPEED_MM_S = 130.0f;
constexpr bool LINE_HOLD_SPEED = true;
constexpr float LINE_HOLD_LAG_MM = 20.0f; // most the distance reference leads or trails
// Extra duty over that bump when held below LINE_STUCK_SPEED_MM_S (not verified on the robot).
constexpr float LINE_STUCK_SPEED_MM_S = 50.0f;
constexpr uint16_t LINE_STUCK_MS = 100;
constexpr float LINE_BOOST_MAX_DUTY = 200.0f;
constexpr float LINE_BOOST_DUTY_PER_S = 600.0f;
// A lost line is searched for toward the last seen side, then `LineLost` after the timeout.
// LINE_END_LOST_MM 0 = off.
constexpr float LINE_SEARCH_RATE_DPS = 60.0f;
constexpr float LINE_SEARCH_SPEED_MM_S = 0.0f;
constexpr uint16_t LINE_LOST_TIMEOUT_MS = 3000;
constexpr float LINE_END_LOST_MM = 0.0f;

// ---- The line's start ------------------------------------------- [DESIGN] --
// The gap and the board off Section A look like the line's end: for this far the line is neither
// over nor searched for. It must be straight and shorter than the line.
constexpr float LINE_START_ZONE_MM = 500.0f;

// ---- End onto Section B's floor ---------------------------------- [TUNED] --
// Black (or air) for LINE_FLOOR_BLACK_MM is off the board; then white, or black to
// LINE_FLOOR_LONG_MM, is the floor. Worked in the three trials of 2026-12-09.
constexpr float LINE_FLOOR_BLACK_MM = 12.0f;
constexpr float LINE_FLOOR_LONG_MM = 60.0f;
static_assert(LINE_FLOOR_BLACK_MM < LINE_FLOOR_LONG_MM, "the long black must be the longer");

// ---- Onto the entry tile ----------------------------------------- [TUNED] --
// Drive on until marker B is told (mission/BridgeEntry.h), else the side walls, else NoMarker.
constexpr float LINE_TO_B_SPEED_MM_S = 130.0f;
constexpr float ENTRY_MARKER_WITHIN_MM = 1.5f * TILE_PITCH_MM;
// With no marker, stop at this front reading: past where a late marker would be told.
constexpr float ENTRY_FRONT_STOP_MM = FRONT_STOP_MM - 20.0f;
// Centring on the way in: degrees per mm off the middle, up to the limit.
constexpr float ENTRY_WALL_KP = 0.6f;
constexpr float ENTRY_STEER_MAX_DEG = 10.0f;
// Without the marker: stop this far past where both side walls were first heard (not verified
// on the robot).
constexpr float ENTRY_WALLS_TO_CENTRE_MM = 180.0f;
constexpr float ENTRY_WALLS_LAG_S = 0.045f;
constexpr float ENTRY_WALLS_ARM_MM = 500.0f;
