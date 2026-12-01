// ============================================================================
//  spec/tuning/FloorPattern.h  --  what the IR array must see to call the approach marker, the gap,
//  the air and Section B's finish (sense/FloorPattern.h).
//  The sizes the windows surround: measurements/Arena.h.
// ============================================================================

#pragma once

#include <stdint.h>
#include "spec/measurements/Arena.h"
#include "spec/measurements/Robot.h"
#include "spec/tuning/WallFollow.h"

// ---- Marker A windows ------------------------------------------- [TUNED] --
// Crossing the marker the array sees white, black, white (sizes: Arena.h).
constexpr float MARKER_A_FRAME_MIN_MM = 25.0f; // each white frame
constexpr float MARKER_A_FRAME_MAX_MM = 55.0f;
// The far frame counts once this much of it is under the array: with the array 86 mm ahead of the
// axle, a robot at the tile's centre has only ~27 mm of it, and one 10 mm short has 17.
constexpr float MARKER_A_FAR_FRAME_MIN_MM = 12.0f;
constexpr float MARKER_A_CENTRE_MIN_MM = 95.0f; // the black box between them
constexpr float MARKER_A_CENTRE_MAX_MM = 140.0f;
static_assert(MARKER_A_FRAME_MM >= MARKER_A_FRAME_MIN_MM &&
                  MARKER_A_FRAME_MM <= MARKER_A_FRAME_MAX_MM &&
                  MARKER_A_BOX_MM >= MARKER_A_CENTRE_MIN_MM &&
                  MARKER_A_BOX_MM <= MARKER_A_CENTRE_MAX_MM,
              "marker A's measured sizes must lie inside its detection windows");

// ---- Marker B windows ------------------------------- <<TBD CALIBRATION>> --
// A's windows until marker B is measured (#54).
constexpr float MARKER_B_FRAME_MIN_MM = 25.0f;
constexpr float MARKER_B_FRAME_MAX_MM = 55.0f;
constexpr float MARKER_B_FAR_FRAME_MIN_MM = 12.0f;
constexpr float MARKER_B_CENTRE_MIN_MM = 95.0f;
constexpr float MARKER_B_CENTRE_MAX_MM = 140.0f;
static_assert(MARKER_B_FRAME_MM >= MARKER_B_FRAME_MIN_MM &&
                  MARKER_B_FRAME_MM <= MARKER_B_FRAME_MAX_MM &&
                  MARKER_B_BOX_MM >= MARKER_B_CENTRE_MIN_MM &&
                  MARKER_B_BOX_MM <= MARKER_B_CENTRE_MAX_MM,
              "marker B's measured sizes must lie inside its detection windows");

// ---- Finish (Section B) ----------------------------------------- [TUNED] --
// The finish is the only long white in Section B: the array runs over white for this long without
// a break (sense/FloorPattern.h, whiteRunStep). On the robot (2026-11-27, the arena's lighting,
// which the competition keeps) the finish tile read 705-880 on every channel and the floor and its
// tape 990-1011; every sweep inside the white was White, one at its edge Mixed, and the edge sat
// within ~7 mm driving in and backing out. A break of any other class shorter than
// FINISH_GLITCH_MM is bridged.
constexpr float FINISH_WHITE_MIN_MM = 80.0f;
constexpr float FINISH_GLITCH_MM = 10.0f;
// A marker's frame, however long its window allows, and a bridged break are not a finish.
static_assert(FINISH_WHITE_MIN_MM >= MARKER_B_FRAME_MAX_MM + FINISH_GLITCH_MM &&
                  FINISH_WHITE_MIN_MM >= MARKER_A_FRAME_MAX_MM + FINISH_GLITCH_MM,
              "a marker's white frame could be taken for the finish");
// The finish has to be told before the step decides the tile it is driving to (the walls'
// verdict, WALL_SAMPLE_LEAD_MM before the centre, after a window of WALL_SAMPLE_WINDOW_MM): told
// later, the robot runs on and stops a tile too far. The white starts FINISH_WHITE_MM / 2 before
// the centre, under the array, which is IR_ARRAY_FORWARD_OFFSET_MM ahead of the axle.
static_assert(FINISH_WHITE_MM / 2 + IR_ARRAY_FORWARD_OFFSET_MM - FINISH_WHITE_MIN_MM >=
                  WALL_SAMPLE_LEAD_MM + WALL_SAMPLE_WINDOW_MM,
              "the finish would be told after the step has decided to run on");
static_assert(FINISH_WHITE_MIN_MM < FINISH_WHITE_MM, "the finish's white is shorter than its rule");

// ---- Gap and air ------------------------------------------------ [TUNED] --
// The ~37 mm gap reads as air for about 21 mm of it.
constexpr float GAP_MIN_MM = 12.0f;     // air for this long = the gap
constexpr float FLOOR_GLITCH_MM = 4.0f; // a change shorter than this is noise
// Air: at least IR_AIR_CHANNELS channels at IR_AIR_COUNTS or more. On the robot (2026-10-15, bench,
// the arena's lighting): the array lifted clear of everything reads 1021-1023 on every channel; the
// black maze floor reads 1009-1020 (channel means 1009-1016, sd 3.4), so a threshold of 1010 on 7
// channels called the bare floor air. 1018 on 7 channels needs the whole array to be saturated: the
// floor gets there on one or two channels at a time, not seven. The gap before the ramp read
// 1016-1023 in PR #28's scans; recheck it against this threshold on the real course. 0 turns the
// detection off.
constexpr uint16_t IR_AIR_COUNTS = 1018;
constexpr uint8_t IR_AIR_CHANNELS = 7;
