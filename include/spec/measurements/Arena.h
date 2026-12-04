// ============================================================================
//  spec/measurements/Arena.h  --  the arena as built: tiles, walls, markers, bridge floor.
//  Each marker and bridge line has its own constants, even where the rules say they match.
//  A is the mid-evaluation arena (tag v0.1-section-a); B is Section B's, not yet measured (but for
//  the finish tile).
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Walls and corridors -------------------------------------- [MEASURED] --
// The team's maze, by ruler (2026-11-27). It is built by hand, so no two tiles are quite the same.
//   WALL_THICKNESS_MM   one wall board: 9 mm
//   CORRIDOR_*_MM       the gap between two facing walls, inside face to inside face: 245-258 mm
constexpr float WALL_THICKNESS_MM = 9.0f;
constexpr float CORRIDOR_MIN_MM = 245.0f;
constexpr float CORRIDOR_MAX_MM = 258.0f;

// ---- Tile pitch ----------------------------------------------- [MEASURED] --
// Centre of one tile to the centre of the next: the gap between the walls plus one wall
// (245 + 9 ... 258 + 9 = 254 ... 267 mm). TILE_PITCH_MM is the middle of that, what the robot
// expects before it has measured a tile; the step then measures each one from where the side walls
// end (mission/StepCell.h). The rules' 250 was held at the mid-evaluation.
constexpr uint16_t TILE_PITCH_MM = 260;
static_assert(TILE_PITCH_MM >= CORRIDOR_MIN_MM + WALL_THICKNESS_MM &&
                  TILE_PITCH_MM <= CORRIDOR_MAX_MM + WALL_THICKNESS_MM,
              "the expected pitch must lie within the measured gap plus one wall");
constexpr uint16_t WALL_HEIGHT_MM = 100;

// ---- Marker A ------------------------------------------------ [MEASURED] --
// Section A, before the bridge-out: a white frame around a black box, sizes along the path (three
// scans: white 36-42, black 116-119, white 37-41 mm). Detection windows: tuning/FloorPattern.h.
constexpr float MARKER_A_FRAME_MM = 36.5f; // white, each side of the box
constexpr float MARKER_A_BOX_MM = 118.0f;

// ---- Marker B ------------------------------------------ <<TBD HARDWARE>> --
// Section B, before the bridge-in: the same white frame around a black box as marker A (the team's
// photos, 2026-12-04). A's sizes until measured on it (#54).
constexpr float MARKER_B_FRAME_MM = 36.5f;
constexpr float MARKER_B_BOX_MM = 118.0f;

// ---- Finish tile --------------------------------------------- [MEASURED] --
// Section B's finish: a white square on a tile, edged with black tape, ~17 mm of it on each side.
// The white along a side, by ruler on the practice tile (2026-11-27). Where the finish is placed
// changes from run to run; only its look is fixed. Detection: tuning/FloorPattern.h.
constexpr float FINISH_WHITE_MM = 215.0f;

// ---- Bridge-out floor ---------------------------------------- [MEASURED] --
// Along the exit direction from marker A's tile centre (PR #28 scans): the tile edge, ~20 mm of
// black strip, the ~37 mm gap, a dark patch, then the white board with the line.
constexpr float BRIDGE_OUT_STRIP_FROM_MM = 125.0f;
constexpr float BRIDGE_OUT_GAP_FROM_MM = 145.0f;
constexpr float BRIDGE_OUT_GAP_TO_MM = 182.0f;
constexpr float BRIDGE_OUT_BOARD_FROM_MM = 190.0f;
constexpr float BRIDGE_OUT_LINE_WIDTH_MM = 24.0f; // the rules say 30

// ---- Bridge-in floor ----------------------------------- <<TBD HARDWARE>> --
// The bridge-out line's width until measured (#54).
constexpr float BRIDGE_IN_LINE_WIDTH_MM = 24.0f;
// The ramp up into Section B ends on the entry tile's edge, and the line runs to it (the team's
// photos, 2026-12-04): from the board's end to the entry tile's centre, half a tile, until
// measured. About 35 mm of black floor lie between the board's end and marker B's frame.
constexpr float BRIDGE_IN_BOARD_TO_CENTRE_MM = TILE_PITCH_MM / 2.0f;
