// ============================================================================
// Placement.h  --  where the N x N maze can lie in the (2N-1) x (2N-1) map. Only visited tiles,
// the start, the current tile and the goal are certain to be inside; open edges are not used (one
// stray echo would move the window). docs/architecture/modules/maze.md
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

// Inclusive.
struct Window {
    uint8_t colLo, colHi, rowLo, rowHi;
};

template <uint8_t N> constexpr Window windowAt(uint8_t col0, uint8_t row0)
{
    return {col0, static_cast<uint8_t>(col0 + N - 1), row0, static_cast<uint8_t>(row0 + N - 1)};
}

// Every placement holding the visited tiles and `goal`; none if the map is contradictory.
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
