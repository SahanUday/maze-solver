// ============================================================================
//  spec/tuning/LineFollow.h  --  line-following gains, speed, search and slowdown, the line's end
//  onto Section B's floor and the drive onto the entry tile (mission/BridgeEntry.h).
//  The line's width: BRIDGE_OUT_LINE_WIDTH_MM / BRIDGE_IN_LINE_WIDTH_MM in measurements/Arena.h.
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/measurements/Arena.h"
#include "spec/tuning/WallFollow.h"

// ---- Line following --------------------------------------------- [TUNED] --
// Line following (PR #28, 2026-10-15, tools/probe/motion.cpp `L`, a 24 mm black line on a white
// floor, 50 cm runs from 11 mm off-centre, 170 mm/s). The follower steers by adding a heading
// offset to the CURRENT heading, so with proportional gain alone the error behaves like an
// integrator and oscillates: KP_LINE 0.3, no D: +-20 mm swings that did not die away; 0.12, no D:
// worse (overshoot to +24 mm, the edge of the array), because a lower gain is less damped. Adding
// D settles it: KP 0.3 + KD 0.15 reached zero in 90-140 mm and held +-5 mm (sd 2.5-3.3 mm) from
// either side.
// Raised to 0.9 / 0.3 on the competition arena (2026-12-08): with 0.3 / 0.15 the line was 12-16 mm
// off the array's middle on average, and at speed the robot ran wide of the arc before the ramp.
// docs/architecture/decisions/0041-run-the-line-at-450-mm-s-with-the-speed-held.md
constexpr float KP_LINE = 0.9f;
constexpr float KD_LINE = 0.3f;
constexpr float LINE_STEER_MAX_DEG = 25.0f;    // clamp on the heading offset the line may command
constexpr uint8_t LINE_SLOWDOWN_PCT = 43;      // speed kept at the largest line error (0..100)
constexpr float LINE_SLOWDOWN_ERR_MM = 28.0f;  // line error at which that slowdown is reached
constexpr float LINE_SLOWDOWN_FROM_MM = 20.0f; // full speed up to this error
constexpr float LINE_CORNER_ERR_MM = 22.0f;    // a sharp corner from here
// The speed is held on the odometer (LINE_HOLD_SPEED): by feedforward alone it came out at
// 217-221 mm/s on average for a setting of 130 (2026-12-08). 450 carries the robot over the bump at
// the foot of the ramp, where the front caster lifts the drive wheels off the floor: it stuck at
// 200, 230 and 275 mm/s. Four runs of four at 450 reached Section B. Below ~100 mm/s the wheels do
// not start.
constexpr float LINE_SPEED_MM_S = 450.0f;  // cruise speed on the line
constexpr float LINE_ACCEL_MM_S2 = 500.0f; // its acceleration
// Off Section A's marker tile and on to the line (mission/MarkerExit.h): slow, whatever the line's
// own speed; the follower builds up from here.
constexpr float LINE_APPROACH_SPEED_MM_S = 130.0f;
constexpr bool LINE_HOLD_SPEED = true;
constexpr float LINE_HOLD_LAG_MM = 20.0f; // most the distance reference leads or trails
// Over the bump at the foot of the ramp (<<TBD CALIBRATION>>, by trial on the robot): extra duty
// out of 799 for a robot asked to roll that is held below LINE_STUCK_SPEED_MM_S.
constexpr float LINE_STUCK_SPEED_MM_S = 50.0f;
constexpr uint16_t LINE_STUCK_MS = 100;
constexpr float LINE_BOOST_MAX_DUTY = 200.0f;
constexpr float LINE_BOOST_DUTY_PER_S = 600.0f;
// A lost line is searched for by turning toward the side it was last seen on, in place at
// LINE_SEARCH_SPEED_MM_S 0 (recovered the robot at the 90-degree bends of the flat test track),
// and given up after LINE_LOST_TIMEOUT_MS: the motors are cut (`LineLost`). LINE_END_LOST_MM > 0
// would end the run when the line has been gone that far; 0 = off: the robot is powered off at the
// end of the line (or, if it is not, it searches for 3 s and stops).
constexpr float LINE_SEARCH_RATE_DPS = 60.0f;
constexpr float LINE_SEARCH_SPEED_MM_S = 0.0f;
constexpr uint16_t LINE_LOST_TIMEOUT_MS = 3000;
constexpr float LINE_END_LOST_MM = 0.0f;

// ---- End onto Section B's floor ----------------------- <<TBD CALIBRATION>> --
// The board ends on the entry tile's black floor, then marker B's white frame: 35 to 100 mm of
// black between them on the team's arena (photos and robot runs, 2026-12-04). After the line, black
// (air too) for LINE_FLOOR_BLACK_MM is off the board, and the next white or black running on to
// LINE_FLOOR_LONG_MM is the floor (ADR 0037). The first must be shorter than the black before the
// frame and longer than any dark patch on the board that white follows (a seam, a dip). The second
// ends the line where the frame is reached at an angle and its edge reads as the line again; any
// dark stretch that long on the board ends it too (an array lifted at a crest). Check both on the
// robot.
constexpr float LINE_FLOOR_BLACK_MM = 12.0f;
constexpr float LINE_FLOOR_LONG_MM = 60.0f;
static_assert(LINE_FLOOR_BLACK_MM < LINE_FLOOR_LONG_MM, "the long black must be the longer");

// ---- Onto the entry tile ------------------------------ <<TBD CALIBRATION>> --
// From the line's end the robot drives straight on, along the line's last heading, and stops on
// marker B's box centre when the floor pattern tells it (mission/BridgeEntry.h): no distance from
// the board's end is assumed. The marker lies on the tile the board ends on, so it must be told
// before a tile and a half of floor has passed under the array; past that the run ends in
// NoMarker, unless the side walls have given the stop (below).
constexpr float ENTRY_SPEED_MM_S = 130.0f;
constexpr float ENTRY_MARKER_WITHIN_MM = 1.5f * TILE_PITCH_MM;
// With no marker told, a wall ahead ends the drive at this front reading: nearer than a centre's,
// so a marker laid a little past the centre is still told first.
constexpr float ENTRY_FRONT_STOP_MM = FRONT_STOP_MM - 20.0f;
// Centring on the way in: once the array has met white (marker B's frame) and a side wall is
// heard, the held heading is turned toward the middle by this many degrees per mm off it, up to the
// limit.
constexpr float ENTRY_WALL_KP = 0.6f;
constexpr float ENTRY_STEER_MAX_DEG = 10.0f;
// The side walls as the entry's second witness (<<TBD CALIBRATION>>): with no marker told, the
// robot stops this far past where both were first heard (half a tile, plus the 50 mm the side
// sensors sit ahead of the axle), less the distance it covered while they were still unheard. On
// the robot 190 mm flat stopped 65 mm past the centre arriving at ~560 mm/s, and 155 mm there
// stopped on it (2026-12-08).
constexpr float ENTRY_WALLS_TO_CENTRE_MM = 180.0f;
constexpr float ENTRY_WALLS_LAG_S = 0.045f;
constexpr float ENTRY_WALLS_ARM_MM = 500.0f;
