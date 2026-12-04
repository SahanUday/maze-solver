// ============================================================================
//  spec/tuning/WallFollow.h  --  wall presence and centring thresholds, heading trim, front-echo
//  filtering.
// ============================================================================

#pragma once

#include <stdint.h>
#include "spec/tuning/Motion.h"

// ---- Wall centring gains ---------------------------- [TUNED, HOST MODEL] --
// Wall centring: a lateral error (mm) to a heading offset (deg). KP_WALL tuned on the floor,
// 2026-10-14; KI_WALL and the bias limits from the host model with the measured sensor figures.
constexpr float KP_WALL = 0.1f;       // deg per mm; 0.2 and up swings the heading at KI_TURN 60
constexpr float KI_WALL = 0.10f;      // deg per mm per second; learns the heading reference error
constexpr float STEER_MAX_DEG = 8.0f; // clamp on the whole offset

// The corridor's direction is measured over this much travel along one wall (a fitted line, about
// 1 degree of noise at 3 mm sensor noise); the heading frame's error against it is taken out of
// the gyro heading by this share per stretch (stepCellTakeHeadingFix), where the bias integral
// alone relearns it after every turn.
constexpr float WALL_SNAP_MM = 150.0f;
constexpr float WALL_SNAP_GAIN = 0.5f;
constexpr float WALL_SNAP_MIN_DEG = 0.3f;
// What the integral may learn: a 2 deg turn tolerance plus ~4 deg of gyro drift over a run. It is
// dropped when the heading moves this far from where it was learned (a turn).
constexpr float WALL_BIAS_MAX_DEG = 6.0f;
constexpr float WALL_BIAS_RESET_DEG = 20.0f;
// With no wall to confirm it the bias is held this long (a gap of a cell or two), then faded out:
// a bias learned from a bad reading must not steer the robot for ever.
constexpr uint16_t WALL_BIAS_HOLD_MS = 2000;
constexpr float WALL_BIAS_FADE_DEG_S = 4.0f;

// ---- Reversing a tile -------------------------------------- [HOST MODEL] --
// A reverse (stepCellBeginBack) covers what the move before it drove, per tile, at most this much
// over the nominal pitch: wheels that slipped on the way in make the measured distance too long.
// Its wall centring uses the gains above.
constexpr float BACK_OUT_MAX_OVER_MM = 30.0f;

// ---- Wall sensing ----------------------------------------------- [TUNED] --
// Readings are the offset-corrected values in RobotState: the front from the axle, the sides from
// the centreline. Corridors are 245-258 mm between wall faces (Arena.h), so a centred robot is
// ~126 mm from each wall; a gap reads a tile (~260) farther, never "no echo". The front reads true
// to ~3 mm up to 300 mm and up to 6% short beyond; the wall that ends the cell is 176-206 mm ahead
// of the axle at the sample point and the next one 430+ mm.
constexpr uint16_t WALL_PRESENT_SIDE_MM = 250;  // side reading below this = wall
constexpr uint16_t WALL_PRESENT_FRONT_MM = 300; // front reading below this = wall (at the sample)
constexpr uint16_t WALL_CENTER_DIST_MM = 126;   // side reading when centred; one wall only
// Both walls: |left + right - 2 * centre| above this means one reading is wrong (a corridor
// measured 231-235 mm; two readings at 3 mm noise). No centring then; the gyro holds the heading.
constexpr uint16_t WALL_PAIR_TOL_MM = 30;
// A side sensor whose reading does not change at all over this much travel is frozen, not a flat
// wall (driving, the real reading scatters by ~3 mm), so its valid bit is dropped. Not applied at
// rest: standing still, a side wall repeats one value for 460 ms and more (robot, 2026-12-04: 128
// and 132 mm in turn at 128 mm, the sensor's 4 mm steps), and the start check (#65) needs it. 60 mm
// is the 400 ms it was by time, at the exploring speed.
constexpr float SIDE_FROZEN_MM = 60.0f;
constexpr uint16_t FRONT_STOP_MM = 126; // front reading when stopped at a cell centre
// Braking from SEARCH_SPEED_MM_S at ACCEL_MM_S2 takes v^2 / 2a = 22 mm; at 150 mm/s a sensor
// updates every 60 ms (9 mm), so 30 mm holds about 3 echoes.
constexpr uint16_t WALL_SAMPLE_LEAD_MM = 50;   // walls are sampled this far before the centre
constexpr uint16_t WALL_SAMPLE_WINDOW_MM = 30; // ...over this much travel
static_assert(WALL_SAMPLE_LEAD_MM >= SEARCH_SPEED_MM_S * SEARCH_SPEED_MM_S / (2.0f * ACCEL_MM_S2),
              "the decision point must be at least a braking distance from the centre");
// A front echo moves the stop only if it puts the wall within this of the echo before (two echoes
// jitter +-4 mm each, plus a tick of travel). Not yet checked against logged stray echoes.
constexpr float FRONT_AGREE_MM = 15.0f;
// Weight of each accepted front echo in the stop; the front alternated 110/119 mm at a dead end.
constexpr float FRONT_ANCHOR_FILTER = 0.3f;
// The front sensor returns nothing below ~30 mm raw, 114 mm from the axle, and a stop lands 109 to
// 126 mm: a move that begins in that zone hears no echo. A first echo is waited for this long (5
// refresh periods, three misses at the 120 ms a missed slot costs), then the wall is taken to be in
// the dead zone. 0 = never wait.
constexpr uint16_t FRONT_BLIND_MS = 300;
// A front reading that does not change over this much travel is frozen: approaching a wall it
// changes by the distance covered. Not applied at rest, where it repeats (sd 0.0 at 300 mm).
constexpr float FRONT_FROZEN_MM = 60.0f;

// ---- Tile boundaries -------------------------------------------- [TUNED] --
// The tiles are not one size (Arena.h), so the step measures where each begins: a side wall that
// ends or begins is a tile boundary (sense/WallEdge.h). Side readings below EDGE_WALL_MAX_MM are
// the tile's own wall (~126 centred); above EDGE_OPEN_MIN_MM, open (the next wall over, ~380+);
// between, the beam is half on a wall's end and says nothing. EDGE_CONFIRM readings of the new kind
// in a row make an edge (a side refreshes every 60 ms, ~9 mm at the search speed).
constexpr uint16_t EDGE_WALL_MAX_MM = 200;
constexpr uint16_t EDGE_OPEN_MIN_MM = 290;
constexpr uint8_t EDGE_CONFIRM = 2;
// An edge is believed as the boundary of the tile being driven to only this close to where that
// boundary was expected: farther, it is something else (a post, a stray echo).
constexpr float EDGE_GATE_MM = 70.0f;
// The beam could hear a wall's end before the sensor reaches it and after it has passed: by the
// wall's distance times the tangent of this angle. Measured on the robot (2026-11-30, 150 mm/s past
// a one-tile gap): the wall's end and the next wall's start came 253 mm apart, the gap itself
// (245-258 mm corridors): the edge is heard where it is, no reach either way.
constexpr float SIDE_EDGE_BEAM_DEG = 0.0f;
// The tile size learned from boundary to boundary is kept within these, and moved this share of
// the way to each new measure.
constexpr float TILE_PITCH_MIN_MM = 240.0f;
constexpr float TILE_PITCH_MAX_MM = 280.0f;
constexpr float PITCH_LEARN_GAIN = 0.3f;
static_assert(EDGE_WALL_MAX_MM < EDGE_OPEN_MIN_MM, "the edge thresholds overlap");
