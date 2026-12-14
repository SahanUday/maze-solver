// ============================================================================
// spec/tuning/FloorPattern.h  --  what the IR array must see (sense/FloorPattern.h). Sizes:
// measurements/Arena.h.
// ============================================================================

#pragma once

#include <stdint.h>
#include "spec/measurements/Arena.h"
#include "spec/measurements/Robot.h"
#include "spec/tuning/WallFollow.h"

// ---- Marker windows (A and B) ----------------------------------- [TUNED] --
constexpr float MARKER_FRAME_MIN_MM = 25.0f; // each white frame
constexpr float MARKER_FRAME_MAX_MM = 55.0f;
// The array leads the axle by 86 mm, so a robot on the centre has only ~27 mm of the far frame.
constexpr float MARKER_FAR_FRAME_MIN_MM = 12.0f;
constexpr float MARKER_CENTRE_MIN_MM = 95.0f; // the black box between them
constexpr float MARKER_CENTRE_MAX_MM = 140.0f;
static_assert(MARKER_FRAME_MM >= MARKER_FRAME_MIN_MM && MARKER_FRAME_MM <= MARKER_FRAME_MAX_MM &&
                  MARKER_BOX_MM >= MARKER_CENTRE_MIN_MM && MARKER_BOX_MM <= MARKER_CENTRE_MAX_MM,
              "the marker's measured sizes must lie inside its detection windows");

// ---- Finish (Section B) ----------------------------------------- [TUNED] --
// The only long white in Section B. On the robot (2026-11-27) it read 705-880, the floor and
// tape 990-1011.
constexpr float FINISH_WHITE_MIN_MM = 80.0f;
constexpr float FINISH_GLITCH_MM = 10.0f;
// A marker's frame, however long its window allows, and a bridged break are not a finish.
static_assert(FINISH_WHITE_MIN_MM >= MARKER_FRAME_MAX_MM + FINISH_GLITCH_MM,
              "a marker's white frame could be taken for the finish");
// The finish must be told before the step decides the next tile, or the robot overshoots.
static_assert(FINISH_WHITE_MM / 2 + IR_ARRAY_FORWARD_OFFSET_MM - FINISH_WHITE_MIN_MM >=
                  WALL_SAMPLE_LEAD_MM + WALL_SAMPLE_WINDOW_MM,
              "the finish would be told after the step has decided to run on");
static_assert(FINISH_WHITE_MIN_MM < FINISH_WHITE_MM, "the finish's white is shorter than its rule");

// ---- Gap and air ------------------------------------------------ [TUNED] --
// The ~37 mm gap reads as air for about 21 mm.
constexpr float GAP_MIN_MM = 12.0f;     // air for this long = the gap
constexpr float FLOOR_GLITCH_MM = 4.0f; // a change shorter than this is noise
// At least IR_AIR_CHANNELS at IR_AIR_COUNTS or more. Lifted array reads 1021-1023, the black
// floor 1009-1020 (2026-10-15), so it needs 1018 on 7 channels. 0 = off.
constexpr uint16_t IR_AIR_COUNTS = 1018;
constexpr uint8_t IR_AIR_CHANNELS = 7;
