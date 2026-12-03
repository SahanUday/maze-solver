// Two start-relative maps hold the same walls and the same visited tiles.
#pragma once

#include <string.h>

#include "Maze.h"

template <uint8_t N> static bool sameMap(const maze::ExplorerT<N> &a, const maze::ExplorerT<N> &b)
{
    return memcmp(a.cell, b.cell, sizeof a.cell) == 0 &&
           memcmp(a.visited, b.visited, sizeof a.visited) == 0;
}
