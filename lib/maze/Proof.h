// ============================================================================
//  Proof.h  --  is the best known path to a tile the shortest it can be? Reads the map of Maze.h,
//  stores nothing. No hardware, no Arduino.h - testable under env:native.
//
//  Two floods from the start tile over edges that are not walls:
//      open    every edge counts, but only inside the maze: the shortest path there could be
//      closed  only checked edges count: the shortest path known
//  Where the maze lies in the map is not always certain (Placement.h), so the open flood is made
//  once per possible placement and the shortest wins: the maze that is there can be no worse.
//  Equal: no unchecked edge can do better. Otherwise the unchecked edge nearest the start on the
//  open path is the next to look at.
//  explorerRoute() is the closed flood alone: the first step of the way to a tile.
//  docs/architecture/modules/maze.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "Maze.h"
#include "Placement.h"

namespace maze
{

enum class ProofStatus : uint8_t {
    NoPlacement, // the tiles visited and the checked edges fit in no maze: the map is wrong
    NoRoute,     // no path, even with every unchecked edge open
    Proved,      // `length` is the shortest path
    NotYet,      // an unchecked edge could make it shorter: look at `lookDir` from `lookTile`
};

struct Proof {
    ProofStatus status = ProofStatus::NoRoute;
    uint16_t length = 0;   // steps: the shortest path (Proved), or the shortest it could still be
    uint16_t lookTile = 0; // NotYet: a cell index, reached from the start by checked edges only
    Dir lookDir = Dir::North;
};

namespace detail
{

constexpr uint16_t kNoPath = 0xFFFF;

// Steps from `from` to `goal` by breadth-first search inside `win`, or kNoPath. `closed`: only
// checked edges pass. `avoidStart`: the start tile does not. Leaves the direction each reached cell
// was entered by in `e.seen` (of the last call).
template <uint8_t N>
inline uint16_t flood(ExplorerT<N> &e, typename ExplorerT<N>::Index from,
                      typename ExplorerT<N>::Index goal, bool closed, const Window &win,
                      bool avoidStart = false)
{
    using E = ExplorerT<N>;
    using Index = typename E::Index;
    for (uint16_t i = 0; i < E::kCells; ++i) {
        e.seen[i] = kUnseen;
    }
    if (from == goal) {
        return 0;
    }
    Index head = 0;
    Index tail = 0;
    e.seen[from] = 0; // reached, entered by no direction
    e.queue[tail++] = from;
    for (uint16_t steps = 1; head < tail; ++steps) {
        const Index levelEnd = tail;
        while (head < levelEnd) {
            const Index cur = e.queue[head++];
            for (uint8_t d = 0; d < 4; ++d) {
                const Dir dir = static_cast<Dir>(d);
                Index next = 0;
                if ((e.cell[cur] & wallBit(dir)) != 0 ||
                    (closed && (e.cell[cur] & checkedBit(dir)) == 0) ||
                    !E::neighbour(cur, dir, next) || !inWindow<N>(next, win) ||
                    e.seen[next] != kUnseen || (avoidStart && next == E::kStart)) {
                    continue;
                }
                e.seen[next] = d;
                if (next == goal) {
                    return steps;
                }
                e.queue[tail++] = next;
            }
        }
    }
    return kNoPath;
}

// Walks the path a flood left in `e.seen` from `goal` back to `from`, calling `visit(prev, d)` for
// each step: `d` is the direction of the step out of tile `prev`.
template <uint8_t N, typename Visit>
inline void walkBack(const ExplorerT<N> &e, typename ExplorerT<N>::Index from,
                     typename ExplorerT<N>::Index goal, Visit visit)
{
    for (typename ExplorerT<N>::Index cur = goal; cur != from;) {
        const Dir d = static_cast<Dir>(e.seen[cur]);
        typename ExplorerT<N>::Index prev = 0;
        ExplorerT<N>::neighbour(cur, opposite(d), prev); // always inside the map
        visit(prev, d);
        cur = prev;
    }
}

} // namespace detail

// Uses the planner's scratch (`seen`, `queue`).
template <uint8_t N>
inline Proof explorerProof(ExplorerT<N> &e, typename ExplorerT<N>::Index from,
                           typename ExplorerT<N>::Index goal)
{
    Proof p;
    const Placements places = explorerPlacements(e, goal);
    if (!places.any()) {
        p.status = ProofStatus::NoPlacement;
        return p;
    }
    const uint16_t known = detail::flood(e, from, goal, true, wholeMap<N>());
    uint16_t best = detail::kNoPath;
    Window bestWin = wholeMap<N>();
    for (uint8_t col = 0; col < N; ++col) {
        for (uint8_t row = 0; row < N; ++row) {
            if (((places.cols >> col) & 1) == 0 || ((places.rows >> row) & 1) == 0) {
                continue;
            }
            const Window win = windowAt<N>(col, row);
            const uint16_t len = detail::flood(e, from, goal, false, win);
            if (len < best) {
                best = len;
                bestWin = win;
            }
        }
    }
    if (best == detail::kNoPath && known == detail::kNoPath) {
        return p; // NoRoute
    }
    if (known < best) { // a checked path leaves every placement: no maze holds the map
        p.status = ProofStatus::NoPlacement;
        return p;
    }
    p.length = best;
    if (best == known) {
        p.status = ProofStatus::Proved;
        return p;
    }
    // The last unchecked edge met walking the best open path back is the nearest the start.
    detail::flood(e, from, goal, false, bestWin); // leaves that path in e.seen
    p.status = ProofStatus::NotYet;
    detail::walkBack(e, from, goal, [&](typename ExplorerT<N>::Index prev, Dir d) {
        if ((e.cell[prev] & checkedBit(d)) == 0) {
            p.lookTile = prev;
            p.lookDir = d;
        }
    });
    return p;
}

// First step of the shortest path from `from` to `goal` over checked edges, keeping out of the
// start tile when another way exists (re-entering it before the finish aborts the attempt); with
// `mustAvoidStart` always, so that a goal reachable only through it has no route. False: no such
// path, or `from` is the goal. Uses the planner's scratch.
template <uint8_t N>
inline bool explorerRoute(ExplorerT<N> &e, typename ExplorerT<N>::Index from,
                          typename ExplorerT<N>::Index goal, Dir &step, bool mustAvoidStart = false)
{
    if (from == goal) {
        return false;
    }
    if (detail::flood(e, from, goal, true, wholeMap<N>(), true) == detail::kNoPath &&
        (mustAvoidStart || detail::flood(e, from, goal, true, wholeMap<N>()) == detail::kNoPath)) {
        return false;
    }
    // The last step met walking back is the one that leaves `from`.
    detail::walkBack(e, from, goal, [&](typename ExplorerT<N>::Index, Dir d) { step = d; });
    return true;
}

} // namespace maze
