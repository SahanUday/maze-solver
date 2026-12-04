// ============================================================================
//  Placement.h  --  where the N x N maze can lie in the explorer's (2N-1) x (2N-1) map. Reads the
//  map, stores nothing. No hardware, no Arduino.h - testable under env:native.
//
//  The start tile is the map's centre, so the maze's first column and row are each at map offset
//  0..N-1. Only tiles the robot has been on are certain to be inside the maze: the start, the tile
//  it stands on, the goal (stopped on, so never observed) and every visited tile. An edge heard
//  open is not used: one stray echo through an outer wall would move the window.
//  Each constraint bounds one axis, so the possible placements are every column offset in `cols`
//  with every row offset in `rows`. docs/architecture/modules/maze.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "Maze.h"

namespace maze
{

// Bit k of `cols` (`rows`): the maze's first column (row) is map column (row) k.
struct Placements {
    uint16_t cols = 0;
    uint16_t rows = 0;
    bool any() const
    {
        return cols != 0 && rows != 0;
    }
};

// A rectangle of map cells, inclusive.
struct Window {
    uint8_t colLo, colHi, rowLo, rowHi;
};

template <uint8_t N> constexpr Window wholeMap()
{
    return {0, static_cast<uint8_t>(ExplorerT<N>::kSide - 1), 0,
            static_cast<uint8_t>(ExplorerT<N>::kSide - 1)};
}

// The maze if it begins at map column `col0` and row `row0`.
template <uint8_t N> constexpr Window windowAt(uint8_t col0, uint8_t row0)
{
    return {col0, static_cast<uint8_t>(col0 + N - 1), row0, static_cast<uint8_t>(row0 + N - 1)};
}

template <uint8_t N> inline bool inWindow(typename ExplorerT<N>::Index idx, const Window &w)
{
    constexpr uint8_t side = ExplorerT<N>::kSide;
    const uint8_t row = static_cast<uint8_t>(idx / side);
    const uint8_t col = static_cast<uint8_t>(idx % side);
    return col >= w.colLo && col <= w.colHi && row >= w.rowLo && row <= w.rowHi;
}

// Every placement that holds the tiles the robot has been on and `goal`; none when they cannot
// all lie in one N x N maze (a contradictory map).
template <uint8_t N>
inline Placements explorerPlacements(const ExplorerT<N> &e, typename ExplorerT<N>::Index goal)
{
    static_assert(N <= 16, "a placement offset is a bit of a 16-bit mask");
    using E = ExplorerT<N>;
    constexpr uint8_t side = E::kSide;
    uint8_t colLo = side;
    uint8_t colHi = 0;
    uint8_t rowLo = side;
    uint8_t rowHi = 0;
    auto include = [&](typename E::Index idx) {
        const uint8_t row = static_cast<uint8_t>(idx / side);
        const uint8_t col = static_cast<uint8_t>(idx % side);
        colLo = col < colLo ? col : colLo;
        colHi = col > colHi ? col : colHi;
        rowLo = row < rowLo ? row : rowLo;
        rowHi = row > rowHi ? row : rowHi;
    };
    include(E::kStart);
    include(e.pos);
    include(goal);
    for (uint16_t i = 0; i < E::kCells; ++i) {
        if (explorerVisited(e, static_cast<typename E::Index>(i))) {
            include(static_cast<typename E::Index>(i));
        }
    }
    Placements p;
    for (uint8_t k = 0; k < N; ++k) {
        if (k <= colLo && k + N - 1 >= colHi) {
            p.cols = static_cast<uint16_t>(p.cols | (1u << k));
        }
        if (k <= rowLo && k + N - 1 >= rowHi) {
            p.rows = static_cast<uint16_t>(p.rows | (1u << k));
        }
    }
    return p;
}

} // namespace maze
