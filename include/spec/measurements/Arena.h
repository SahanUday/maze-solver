// ============================================================================
// spec/measurements/Arena.h  --  the arena as built. A is the mid-evaluation arena (tag
// v0.1-section-a); Section B's is not yet measured (but for the finish tile).
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Walls and corridors -------------------------------------- [MEASURED] --
// Hand built (2026-11-27): 9 mm boards, corridors 245-258 mm between wall faces.
constexpr float WALL_THICKNESS_MM = 9.0f;
constexpr float CORRIDOR_MIN_MM = 245.0f;
constexpr float CORRIDOR_MAX_MM = 258.0f;

// ---- Tile pitch ----------------------------------------------- [MEASURED] --
// Corridor plus one wall (254-267 mm). The step then measures each tile (mission/StepCell.h).
constexpr uint16_t TILE_PITCH_MM = 260;
static_assert(TILE_PITCH_MM >= CORRIDOR_MIN_MM + WALL_THICKNESS_MM &&
                  TILE_PITCH_MM <= CORRIDOR_MAX_MM + WALL_THICKNESS_MM,
              "the expected pitch must lie within the measured gap plus one wall");
constexpr uint16_t WALL_HEIGHT_MM = 100;

// ---- Markers ------------------------------------------------- [MEASURED] --
// Marker A and marker B are the same design (rules p.3). Three scans of A: white 36-42, black
// 116-119, white 37-41 mm.
constexpr float MARKER_FRAME_MM = 36.5f; // white, each side of the box
constexpr float MARKER_BOX_MM = 118.0f;

// ---- Finish tile --------------------------------------------- [MEASURED] --
// White square edged with ~17 mm of black tape (practice tile, 2026-11-27).
constexpr float FINISH_WHITE_MM = 215.0f;

// ---- Bridge-out floor ---------------------------------------- [MEASURED] --
// Along the exit direction from marker A's centre (PR #28): tile edge, black strip, gap, dark
// patch, then the white board with the line.
constexpr float BRIDGE_OUT_STRIP_FROM_MM = 125.0f;
constexpr float BRIDGE_OUT_GAP_FROM_MM = 145.0f;
constexpr float BRIDGE_OUT_GAP_TO_MM = 182.0f;
constexpr float BRIDGE_OUT_BOARD_FROM_MM = 190.0f;
constexpr float BRIDGE_OUT_LINE_WIDTH_MM = 24.0f; // the rules say 30
