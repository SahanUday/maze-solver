// Ready-made arenas and floors: fill a World with one.
#pragma once

#include "../../model/Terrain.h"
#include "../MazeGen.h"
#include "Floor.h"
#include "World.h"
#include "spec/fixed/Rules.h"
#include "spec/measurements/Arena.h"

namespace world
{

enum class Gap : uint8_t {
    Air,  // nothing under the array
    Dark, // something dark under it, as the first real course read
    None  // no gap: the board meets the tile's edge and runs down a ramp, as on the team's arena
          // (photos, 2026-12-04)
};

// The wheels as measured on the robot (model/Chassis.h), in place of the default model's.
inline void measuredWheels(World &w)
{
    w.plant.sustain = model::MEASURED_KEEP_ROLLING_DUTY;
    w.plant.sustainRight = model::MEASURED_KEEP_ROLLING_RIGHT;
    w.plant.dutyPerMmS = model::MEASURED_DUTY_PER_MM_S;
    w.plant.rightGain = model::MEASURED_RIGHT_WHEEL_GAIN;
}

// ---- Section A ---------------------------------------------------------------------------------
// Past marker A's tile the line runs straight to this far from the tile's centre, then bends left
// along a bar.
constexpr float BRIDGE_OUT_STRAIGHT_TO_MM = 800.0f;
constexpr float BRIDGE_OUT_BAR_MM = 1500.0f;

// How much farther tile (i, j)'s `side` edge is from its centre than on the nominal grid: what
// the floor outside it moves by in a hand-built maze.
inline float edgeShift(const Arena &a, int i, int j, int side)
{
    switch (side) {
        case 0:
            return a.lx[i + 1] - a.cx(i) - PITCH / 2;
        case 1:
            return a.ly[j + 1] - a.cy(j) - PITCH / 2;
        case 2:
            return a.cx(i) - a.lx[i] - PITCH / 2;
        default:
            return a.cy(j) - a.ly[j] - PITCH / 2;
    }
}

// Marker A on tile (markerI, markerJ), the way out through its `exitDir` side: the strip, the gap,
// the white board with its line, and the ramp (or, with Gap::None, the board from the tile's edge
// and its ramp down). They start at the tile's edge, wherever it is. `markerAt` moves the marker
// off the tile's centre (along the way out, across it), as a hand-laid one may be.
inline Floor bridgeOutFloor(const Arena &a, int markerI, int markerJ, int exitDir,
                            Gap gap = Gap::Dark, Point markerAt = {0.0f, 0.0f})
{
    Floor f;
    f.frame = {a.cx(markerI), a.cy(markerJ), exitDir};
    f.tileI = markerI;
    f.tileJ = markerJ;
    const float e = edgeShift(a, markerI, markerJ, exitDir);
    const float box = MARKER_BOX_MM / 2;
    f.addSquare(markerAt, box + MARKER_FRAME_MM, Surface::Marker);
    f.addSquare(markerAt, box, Surface::MazeFloor);
    // Without a gap the board starts at the tile's edge and its ramp runs down (nose-down).
    const bool butted = gap == Gap::None;
    const float board = (butted ? BRIDGE_OUT_STRIP_FROM_MM : BRIDGE_OUT_BOARD_FROM_MM) + e;
    if (!butted) {
        f.addBand(BRIDGE_OUT_GAP_FROM_MM + e, BRIDGE_OUT_GAP_TO_MM + e,
                  gap == Gap::Dark ? Surface::GapDark : Surface::Air);
    }
    f.addBand(board, FAR_MM, Surface::Board);
    const Point line[] = {{board, 0.0f},
                          {BRIDGE_OUT_STRAIGHT_TO_MM + e, 0.0f},
                          {BRIDGE_OUT_STRAIGHT_TO_MM + e, BRIDGE_OUT_BAR_MM}};
    f.addLine(line, BRIDGE_OUT_LINE_WIDTH_MM);
    f.addRamp(board, board + model::RAMP_LENGTH_MM,
              butted ? -model::RAMP_SLOPE_DEG : model::RAMP_SLOPE_DEG);
    return f;
}

// The team's Section A maze (the photo): marker A on its top-left tile, open to the north.
inline void photoMaze(World &w, Gap gap = Gap::Dark, Point markerAt = {0.0f, 0.0f})
{
    Arena &a = w.arena;
    a.reset(SECTION_A_SIZE_TILES);
    a.closeOuterWalls();
    a.side(0, a.n - 1, 1) = false;
    const struct {
        int row; // from the top of the photo
        int col;
        char side; // E east, S south
    } edges[] = {{0, 0, 'E'}, {1, 0, 'S'}, {3, 0, 'E'}, {0, 2, 'S'},
                 {1, 1, 'E'}, {2, 1, 'E'}, {1, 2, 'S'}, {2, 2, 'E'}};
    for (const auto &e : edges) {
        a.side(e.col, a.n - 1 - e.row, e.side == 'E' ? 0 : 3) = true;
    }
    a.build();
    w.floor = bridgeOutFloor(a, 0, a.n - 1, 1, gap, markerAt);
}

// ---- Section B ---------------------------------------------------------------------------------
// The line board ends at a corner tile of an n x n maze, through one of the tile's two outer walls.
struct Entry {
    int size = SECTION_B_SIZE_TILES; // 1: the board and a single tile
    int corner = 0;                  // 0 south-west, 1 south-east, 2 north-east, 3 north-west
    int opening = 0;                 // which of the corner tile's two outer walls is open
    uint32_t seed = 1;               // the maze
    // The entry tile's floor and marker B's box read as high as air, as the team's Section B floor
    // did on the robot (2026-12-04).
    bool darkFloor = false;
    // Where the board meets the entry tile, from the tile's centre outwards; the marker stays on
    // the centre. On the team's arena the marker's centre lay about 195 mm past the board's end
    // (robot, 2026-12-04).
    float boardEndMm = model::BRIDGE_IN_BOARD_END_MM;
    bool marker = true; // marker B drawn on the entry tile
};

// The two sides of each corner tile that face out of the arena.
constexpr int CORNER_OUTER_SIDES[4][2] = {{2, 3}, {0, 3}, {0, 1}, {2, 1}};

// The line from its far end to the entry tile, in the floor's frame, shaped like the team's board
// (photos, 2026-12-04), not measured: a straight, two sharp right-angle corners, an S-bend, and the
// straight up the ramp onto the entry tile.
constexpr Point BRIDGE_IN_LINE[] = {
    {3400.0f, 0.0f},    {2700.0f, 0.0f},    {2700.0f, -450.0f},
    {1900.0f, -450.0f}, {1750.0f, -480.0f}, {1600.0f, -440.0f},
    {1500.0f, -320.0f}, {1420.0f, -170.0f}, {1300.0f, -60.0f},
    {1120.0f, -10.0f},  {900.0f, 0.0f},     {model::BRIDGE_IN_BOARD_END_MM, 0.0f}};

// A maze tile's side as the world numbers it, for each maze::Dir.
constexpr int WORLD_SIDE[4] = {1, 0, 3, 2};

// The world's walls from a generated maze (row 0 at the top).
inline void wallsOf(const mazegen::RandomMaze &m, Arena &a)
{
    for (int r = 0; r < m.n; ++r) {
        for (int c = 0; c < m.n; ++c) {
            for (int d = 0; d < 4; ++d) {
                if ((m.wall[r * m.n + c] & maze::wallBit(static_cast<maze::Dir>(d))) != 0) {
                    a.side(c, m.n - 1 - r, WORLD_SIDE[d]) = true;
                }
            }
        }
    }
}

// Section A from a random maze (MazeGen.h): marker A on a corner tile, the way out through one of
// the tile's two outer walls (`opening` 0 or 1, as Entry), the board and the line behind it.
inline void randomSectionA(World &w, int corner, int opening, uint32_t seed)
{
    const int n = SECTION_A_SIZE_TILES;
    const mazegen::RandomMaze m = mazegen::randomMaze(static_cast<uint8_t>(n), seed, 2);
    Arena &a = w.arena;
    a.reset(n);
    wallsOf(m, a);
    const int ei = (corner == 1 || corner == 2) ? n - 1 : 0;
    const int ej = (corner == 2 || corner == 3) ? n - 1 : 0;
    const int out = CORNER_OUTER_SIDES[corner][opening];
    a.side(ei, ej, out) = false;
    a.build();
    w.floor = bridgeOutFloor(a, ei, ej, out);
}

// The tile farthest from `from` by steps; -1 in a maze of one tile.
inline int farthestTile(const mazegen::RandomMaze &m, int from)
{
    int farthest = -1;
    int steps = 0;
    for (int t = 0; t < m.n * m.n; ++t) {
        const int d = mazegen::trueDistance(m, from, t);
        if (d > steps) {
            steps = d;
            farthest = t;
        }
    }
    return farthest;
}

// The maze behind the board, marker B on its entry tile, and a white finish tile (the farthest
// from the entry, its white FINISH_WHITE_MM square) the robot sees only on it. As on the team's
// arena (photos, 2026-12-04), the board climbs a ramp whose top meets the entry tile's edge: the
// robot is still nose-up when the array reaches the maze floor.
inline void bridgeIn(World &w, const Entry &e)
{
    const int n = e.size;
    const mazegen::RandomMaze m =
        mazegen::randomMaze(static_cast<uint8_t>(n), e.seed, static_cast<uint8_t>(n));
    Arena &a = w.arena;
    a.reset(n);
    wallsOf(m, a);
    const int ei = (e.corner == 1 || e.corner == 2) ? n - 1 : 0;
    const int ej = (e.corner == 2 || e.corner == 3) ? n - 1 : 0;
    const int out = CORNER_OUTER_SIDES[e.corner][e.opening];
    a.side(ei, ej, out) = false;
    a.build();

    Floor f;
    f.frame = {a.cx(ei), a.cy(ej), out};
    f.tileI = ei;
    f.tileJ = ej;
    const int finish = farthestTile(m, (n - 1 - ej) * n + ei);
    if (finish >= 0) {
        const Point centre = f.frame.at(a.cx(finish % n), a.cy(n - 1 - finish / n));
        f.addSquare(centre, FINISH_WHITE_MM / 2, Surface::Finish); // in its black tape edge
    }
    const float box = MARKER_BOX_MM / 2;
    const Surface floor = e.darkFloor ? Surface::Air : Surface::MazeFloor;
    if (e.darkFloor) {
        f.addSquare({0.0f, 0.0f}, PITCH / 2, floor);
    }
    if (e.marker) {
        f.addSquare({0.0f, 0.0f}, box + MARKER_FRAME_MM, Surface::Marker);
        f.addSquare({0.0f, 0.0f}, box, floor);
    }
    const float boardEnd = e.boardEndMm + edgeShift(a, ei, ej, out);
    f.addBand(boardEnd, FAR_MM, Surface::Board);
    Point line[sizeof BRIDGE_IN_LINE / sizeof BRIDGE_IN_LINE[0]];
    for (size_t k = 0; k < sizeof line / sizeof line[0]; ++k) {
        line[k] = BRIDGE_IN_LINE[k];
    }
    line[sizeof line / sizeof line[0] - 1].along = boardEnd; // the line runs to the board's end
    f.addLine(line, BRIDGE_IN_LINE_WIDTH_MM);
    f.addRamp(boardEnd, boardEnd + model::RAMP_LENGTH_MM, model::RAMP_SLOPE_DEG);
    w.floor = f;
}

// On the line's far end, facing the entry tile.
inline void startOnLine(World &w)
{
    const Xy p = w.floor.frame.from(BRIDGE_IN_LINE[0].along, BRIDGE_IN_LINE[0].lat);
    w.startAt(p.x, p.y, 90.0 * w.floor.frame.dir + 180.0);
}

// On the entry tile, facing into the maze.
// The white tile of a size x size arena, in its tile numbers.
inline bool findFinish(const World &w, int &fi, int &fj, int size = SECTION_B_SIZE_TILES)
{
    for (int j = 0; j < size; ++j) {
        for (int i = 0; i < size; ++i) {
            if (w.floor.surfaceAt(w.arena.cx(i), w.arena.cy(j)) == Surface::Finish) {
                fi = i;
                fj = j;
                return true;
            }
        }
    }
    return false;
}

inline void startOnEntryTile(World &w)
{
    w.start(w.floor.originI(), w.floor.originJ(), (w.floor.frame.dir + 2) & 3);
}

} // namespace world
