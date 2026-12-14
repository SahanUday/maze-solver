// ============================================================================
// spec/tuning/WallFollow.h  --  walls, centring, front echo and tile boundaries.
// ============================================================================

#pragma once

#include <stdint.h>
#include "spec/tuning/Motion.h"

// ---- Wall centring gains ---------------------------- [TUNED, HOST MODEL] --
// Lateral error (mm) to heading offset (deg).
constexpr float KP_WALL = 0.1f;       // deg per mm; 0.2 and up swings the heading at KI_TURN 60
constexpr float KI_WALL = 0.10f;      // deg per mm per second; learns the heading reference error
constexpr float STEER_MAX_DEG = 8.0f; // clamp on the whole offset

// The corridor's direction is fitted over this travel and this share of the gyro frame's error
// is taken out per stretch.
constexpr float WALL_SNAP_MM = 150.0f;
constexpr float WALL_SNAP_GAIN = 0.5f;
constexpr float WALL_SNAP_MIN_DEG = 0.3f;
// 2 deg turn tolerance plus ~4 deg of drift; dropped after a turn.
constexpr float WALL_BIAS_MAX_DEG = 6.0f;
constexpr float WALL_BIAS_RESET_DEG = 20.0f;
// With no wall, hold the bias this long (a cell or two), then fade it.
constexpr uint16_t WALL_BIAS_HOLD_MS = 2000;
constexpr float WALL_BIAS_FADE_DEG_S = 4.0f;

// ---- Reversing a tile -------------------------------------- [HOST MODEL] --
// At most this much over the pitch per tile (slip makes the measured distance long).
constexpr float BACK_OUT_MAX_OVER_MM = 30.0f;

// ---- Wall sensing ----------------------------------------------- [TUNED] --
// Front from the axle, sides from the centreline. A centred robot is ~126 mm from each wall; a
// gap reads a tile farther.
constexpr uint16_t WALL_PRESENT_SIDE_MM = 250;  // side reading below this = wall
constexpr uint16_t WALL_PRESENT_FRONT_MM = 300; // front reading below this = wall (at the sample)
constexpr uint16_t WALL_CENTER_DIST_MM = 126;   // side reading when centred; one wall only
// Two walls that disagree with the corridor width by more: no centring.
constexpr uint16_t WALL_PAIR_TOL_MM = 30;
// A side reading unchanged over this much travel is frozen. Not applied at rest.
constexpr float SIDE_FROZEN_MM = 60.0f;
// How far off centre the robot is, as the fast run's next arc takes it: read this far into a
// move, the heading this square, clamped to the last.
constexpr float SIDE_OFFSET_SETTLE_MM = 60.0f;
constexpr float SIDE_OFFSET_SQUARE_DEG = 8.0f;
constexpr float SIDE_OFFSET_MAX_MM = 40.0f;

constexpr uint16_t FRONT_STOP_MM = 126; // front reading when stopped at a cell centre
// 30 mm holds 2 or 3 echoes at the search speed.
constexpr uint16_t WALL_SAMPLE_LEAD_MM = 50;   // walls are sampled this far before the centre
constexpr uint16_t WALL_SAMPLE_WINDOW_MM = 30; // ...over this much travel
static_assert(WALL_SAMPLE_LEAD_MM >= SEARCH_SPEED_MM_S * SEARCH_SPEED_MM_S / (2.0f * ACCEL_MM_S2),
              "the decision point must be at least a braking distance from the centre");
// A front echo moves the stop only if it agrees with the one before. Not checked on logs.
constexpr float FRONT_AGREE_MM = 15.0f;
constexpr float FRONT_ANCHOR_FILTER = 0.3f;
// The front hears nothing within 114 mm of the axle. Wait this long for a first echo, then
// take the wall to be in the dead zone. 0 = never wait.
constexpr uint16_t FRONT_BLIND_MS = 300;
// A front reading unchanged over this travel is frozen. Not applied at rest.
constexpr float FRONT_FROZEN_MM = 60.0f;

// ---- Tile boundaries -------------------------------------------- [TUNED] --
// A side wall's end or start is a tile boundary (sense/WallEdge.h). Below WALL_MAX is the tile's
// wall, above OPEN_MIN open; EDGE_CONFIRM readings make an edge.
constexpr uint16_t EDGE_WALL_MAX_MM = 200;
constexpr uint16_t EDGE_OPEN_MIN_MM = 290;
constexpr uint8_t EDGE_CONFIRM = 2;
// Believe an edge only this near where the boundary was expected.
constexpr float EDGE_GATE_MM = 70.0f;
// Beam half-angle at a wall's end; measured as none (2026-11-30).
constexpr float SIDE_EDGE_BEAM_DEG = 0.0f;
// The learned tile size stays within these.
constexpr float TILE_PITCH_MIN_MM = 240.0f;
constexpr float TILE_PITCH_MAX_MM = 280.0f;
constexpr float PITCH_LEARN_GAIN = 0.3f;
static_assert(EDGE_WALL_MAX_MM < EDGE_OPEN_MIN_MM, "the edge thresholds overlap");
