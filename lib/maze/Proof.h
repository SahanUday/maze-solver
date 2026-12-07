// ============================================================================
//  Proof.h  --  is the best known route to a tile the cheapest it can be? Reads the map of Maze.h,
//  stores nothing. No hardware, no Arduino.h - testable under env:native.
//
//  Two searches from the start tile over edges that are not walls, costed by a CostModel (Cost.h):
//      open    every edge counts, but only inside the maze: the cheapest route there could be
//      closed  only checked edges count: the cheapest route known
//  Where the maze lies in the map is not always certain (Placement.h), so the open search is made
//  once per possible placement and the cheapest wins: the maze that is there can be no worse.
//  Equal: no unchecked edge can do better. Otherwise the unchecked edge nearest the start on the
//  open route is the next to look at.
//  Two ways to a tile over checked edges: explorerRoute(), the first step by the fewest tiles, and
//  explorerPlanRoute() with explorerRouteNext(), the cheapest by the CostModel.
//  docs/architecture/modules/maze.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "Cost.h"
#include "Maze.h"
#include "Placement.h"

namespace maze
{

enum class ProofStatus : uint8_t {
    NoPlacement, // the tiles visited and the checked edges fit in no maze: the map is wrong
    NoRoute,     // no route, even with every unchecked edge open
    Proved,      // `cost` is the cheapest
    NotYet,      // an unchecked edge could make it cheaper: look at `lookDir` from `lookTile`
};

struct Proof {
    ProofStatus status = ProofStatus::NoRoute;
    uint16_t cost = 0;     // the cheapest route (Proved), or the cheapest it could still be
    uint16_t steps = 0;    // tiles of that route
    uint16_t lookTile = 0; // NotYet: a cell index, reached from the start by checked edges only
    Dir lookDir = Dir::North;
};

namespace detail
{

constexpr uint16_t kNoPath = 0xFFFF;
constexpr uint8_t kNoPred = 0xFF;
constexpr uint8_t kTurnedFrom = 0x10;     // pred: the heading before a turn, in the low bits
constexpr Dir kStartHeading = Dir::North; // the map's own frame: North is how the robot started

// Steps from `from` to `goal` by breadth-first search over the whole map. `closed`: only checked
// edges pass. `avoidStart`: the start tile does not. Leaves the direction each reached cell was
// entered by in `e.seen` (of the last call); a `goal` that is no cell reaches every cell.
template <uint8_t N>
inline uint16_t flood(ExplorerT<N> &e, typename ExplorerT<N>::Index from,
                      typename ExplorerT<N>::Index goal, bool closed, bool avoidStart = false)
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
                    !E::neighbour(cur, dir, next) || e.seen[next] != kUnseen ||
                    (avoidStart && next == E::kStart)) {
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

// The cheapest route from `from` (heading `heading`) to `goal` inside `win`, whatever the heading
// it arrives with, or kNoPath. Labels at or above `bound` are dropped. `closed` and `avoidStart` as
// in flood(). Leaves each state's cost and the way it was reached in `e.cost` and `e.pred`;
// `goalState` is the cheapest arrival there.
//
// A state is a tile and a heading, numbered 4 * (row * N + col) + heading with row and col counted
// from the window's corner. An edge is a turn in place or a straight of k tiles. Tiles whose labels
// changed wait in a queue, each at most once (`seen` marks them), until nothing improves.
template <uint8_t N>
inline uint16_t search(ExplorerT<N> &e, typename ExplorerT<N>::Index from,
                       typename ExplorerT<N>::Index goal, bool closed, const Window &win,
                       const CostModel &model, uint16_t bound, uint16_t &goalState,
                       Dir heading = kStartHeading, bool avoidStart = false)
{
    using E = ExplorerT<N>;
    constexpr uint8_t side = E::kSide;
    constexpr int8_t dRow[4] = {-1, 0, 1, 0};
    constexpr int8_t dCol[4] = {0, 1, 0, -1};
    const uint8_t rows = static_cast<uint8_t>(win.rowHi - win.rowLo + 1);
    const uint8_t cols = static_cast<uint8_t>(win.colHi - win.colLo + 1);
    auto local = [&](typename E::Index idx, uint8_t &r, uint8_t &c) {
        const uint8_t row = static_cast<uint8_t>(idx / side);
        const uint8_t col = static_cast<uint8_t>(idx % side);
        if (row < win.rowLo || row > win.rowHi || col < win.colLo || col > win.colHi) {
            return false;
        }
        r = static_cast<uint8_t>(row - win.rowLo);
        c = static_cast<uint8_t>(col - win.colLo);
        return true;
    };
    uint8_t fr = 0;
    uint8_t fc = 0;
    uint8_t gr = 0;
    uint8_t gc = 0;
    if (!local(from, fr, fc) || !local(goal, gr, gc)) {
        return kNoPath;
    }
    for (uint16_t i = 0; i < 4 * N * N; ++i) {
        e.cost[i] = kNoPath;
        e.pred[i] = kNoPred;
    }
    for (uint16_t i = 0; i < N * N; ++i) {
        e.seen[i] = 0;
    }
    const uint16_t goalTile = static_cast<uint16_t>(gr * N + gc);
    const uint16_t fromState =
        static_cast<uint16_t>(4 * (fr * N + fc) + static_cast<uint8_t>(heading));
    e.cost[fromState] = 0;
    goalState = fromState;
    if (from == goal) {
        return 0;
    }
    uint16_t head = 0;
    uint16_t tail = 0;
    uint16_t waiting = 0;
    auto push = [&](uint16_t tile) {
        if (e.seen[tile] == 0) {
            e.seen[tile] = 1;
            e.queue[tail] = static_cast<typename E::Index>(tile);
            tail = tail + 1 == E::kCells ? 0 : tail + 1;
            ++waiting;
        }
    };
    auto relax = [&](uint16_t state, uint32_t cost, uint8_t how) {
        if (cost < e.cost[state] && cost < bound) {
            e.cost[state] = static_cast<uint16_t>(cost);
            e.pred[state] = how;
            push(state >> 2);
        }
    };
    push(static_cast<uint16_t>(fr * N + fc));
    while (waiting > 0) {
        const uint16_t tile = e.queue[head];
        head = head + 1 == E::kCells ? 0 : head + 1;
        --waiting;
        e.seen[tile] = 0;
        const uint8_t r = static_cast<uint8_t>(tile / N);
        const uint8_t c = static_cast<uint8_t>(tile % N);
        const typename E::Index idx =
            static_cast<typename E::Index>((win.rowLo + r) * side + win.colLo + c);
        for (uint8_t h = 0; h < 4; ++h) {
            const uint16_t from4 = static_cast<uint16_t>(4 * tile + h);
            const uint16_t have = e.cost[from4];
            if (have == kNoPath) {
                continue;
            }
            for (uint8_t q = 1; q < 4; ++q) {
                relax(static_cast<uint16_t>(4 * tile + ((h + q) & 3)),
                      static_cast<uint32_t>(have) + model.turn[q == 2 ? 2 : 1],
                      static_cast<uint8_t>(kTurnedFrom | h));
            }
            const Dir dir = static_cast<Dir>(h);
            int8_t nr = static_cast<int8_t>(r);
            int8_t nc = static_cast<int8_t>(c);
            typename E::Index at = idx;
            for (uint8_t k = 1; k <= kMaxRun; ++k) {
                nr = static_cast<int8_t>(nr + dRow[h]);
                nc = static_cast<int8_t>(nc + dCol[h]);
                typename E::Index next = 0;
                if ((e.cell[at] & wallBit(dir)) != 0 ||
                    (closed && (e.cell[at] & checkedBit(dir)) == 0) || nr < 0 || nr >= rows ||
                    nc < 0 || nc >= cols || !E::neighbour(at, dir, next) ||
                    (avoidStart && next == E::kStart)) {
                    break;
                }
                at = next;
                relax(static_cast<uint16_t>(4 * (nr * N + nc) + h),
                      static_cast<uint32_t>(have) + model.straight[k], k);
            }
        }
    }
    uint16_t best = kNoPath;
    for (uint8_t h = 0; h < 4; ++h) {
        if (e.cost[4 * goalTile + h] < best) {
            best = e.cost[4 * goalTile + h];
            goalState = static_cast<uint16_t>(4 * goalTile + h);
        }
    }
    return best;
}

// Walks the route a search left, from the state it ended in back to its start, calling
// `visit(prev, d)` for each tile entered: `prev` is the cell the step leaves, `d` its direction.
template <uint8_t N, typename Visit>
inline void walkRoute(const ExplorerT<N> &e, const Window &win, uint16_t state, Visit visit)
{
    using E = ExplorerT<N>;
    while (e.pred[state] != kNoPred) {
        const uint8_t how = e.pred[state];
        const uint8_t h = state & 3;
        if ((how & kTurnedFrom) != 0) {
            state = static_cast<uint16_t>((state & ~3u) | (how & 3));
            continue;
        }
        uint8_t r = static_cast<uint8_t>((state >> 2) / N);
        uint8_t c = static_cast<uint8_t>((state >> 2) % N);
        for (uint8_t i = 0; i < how; ++i) {
            r = static_cast<uint8_t>(r - (h == 2 ? 1 : 0) + (h == 0 ? 1 : 0));
            c = static_cast<uint8_t>(c - (h == 1 ? 1 : 0) + (h == 3 ? 1 : 0));
            visit(static_cast<typename E::Index>((win.rowLo + r) * E::kSide + win.colLo + c),
                  static_cast<Dir>(h));
        }
        state = static_cast<uint16_t>(4 * (r * N + c) + h);
    }
}

// The cheapest route over the allowed placements, and the window it lies in (kNoPath: none).
template <uint8_t N>
inline uint16_t cheapestPlaced(ExplorerT<N> &e, const Placements &places,
                               typename ExplorerT<N>::Index from, typename ExplorerT<N>::Index goal,
                               bool closed, const CostModel &model, Window &bestWin,
                               uint16_t &state, Dir heading = kStartHeading,
                               bool avoidStart = false)
{
    uint16_t best = kNoPath;
    for (uint8_t col = 0; col < N; ++col) {
        for (uint8_t row = 0; row < N; ++row) {
            if (((places.cols >> col) & 1) != 0 && ((places.rows >> row) & 1) != 0) {
                const Window win = windowAt<N>(col, row);
                const uint16_t cost =
                    search(e, from, goal, closed, win, model, best, state, heading, avoidStart);
                if (cost < best) {
                    best = cost;
                    bestWin = win;
                }
            }
        }
    }
    return best;
}

// The cheapest route over checked edges, or kNoPath, searched in the box of what they reach. A
// checked edge that reaches beyond any maze (a stray "open" through an outer wall) keeps the search
// to the placements. `win` and `state` are for walkRoute(); `reached`: checked edges lead there.
template <uint8_t N>
inline uint16_t
cheapestChecked(ExplorerT<N> &e, const Placements &places, typename ExplorerT<N>::Index from,
                typename ExplorerT<N>::Index goal, const CostModel &model, Dir heading,
                bool avoidStart, Window &win, uint16_t &state, bool &reached)
{
    using E = ExplorerT<N>;
    constexpr uint8_t side = E::kSide;
    flood(e, from, static_cast<typename E::Index>(E::kCells), true, avoidStart);
    Window reach = {side, 0, side, 0};
    for (uint16_t i = 0; i < E::kCells; ++i) {
        if (e.seen[i] != kUnseen) {
            const uint8_t row = static_cast<uint8_t>(i / side);
            const uint8_t col = static_cast<uint8_t>(i % side);
            reach.colLo = col < reach.colLo ? col : reach.colLo;
            reach.colHi = col > reach.colHi ? col : reach.colHi;
            reach.rowLo = row < reach.rowLo ? row : reach.rowLo;
            reach.rowHi = row > reach.rowHi ? row : reach.rowHi;
        }
    }
    reached = e.seen[goal] != kUnseen;
    win = reach;
    if (!reached) {
        return kNoPath;
    }
    if (reach.colHi - reach.colLo < N && reach.rowHi - reach.rowLo < N) {
        return search(e, from, goal, true, reach, model, kNoPath, state, heading, avoidStart);
    }
    const uint16_t cost =
        cheapestPlaced(e, places, from, goal, true, model, win, state, heading, avoidStart);
    if (cost != kNoPath) {
        // The last placement searched need not be the best: leave the best one's route.
        search(e, from, goal, true, win, model, kNoPath, state, heading, avoidStart);
    }
    return cost;
}

} // namespace detail

// Uses the planner's scratch (`seen`, `queue`, `cost`, `pred`).
template <uint8_t N>
inline Proof explorerProof(ExplorerT<N> &e, typename ExplorerT<N>::Index from,
                           typename ExplorerT<N>::Index goal, const CostModel &model)
{
    using E = ExplorerT<N>;
    Proof p;
    const Placements places = explorerPlacements(e, goal);
    if (!places.any()) {
        p.status = ProofStatus::NoPlacement;
        return p;
    }
    uint16_t state = 0;
    bool reached = false;
    Window knownWin = {};
    const uint16_t known = detail::cheapestChecked(
        e, places, from, goal, model, detail::kStartHeading, false, knownWin, state, reached);
    if (reached && known == detail::kNoPath) {
        p.status = ProofStatus::NoPlacement; // no checked route lies in a maze
        return p;
    }
    Window bestWin = knownWin;
    const uint16_t best =
        detail::cheapestPlaced(e, places, from, goal, false, model, bestWin, state);
    if (best == detail::kNoPath && known == detail::kNoPath) {
        return p; // NoRoute
    }
    if (known < best) { // a checked route leaves every placement: no maze holds the map
        p.status = ProofStatus::NoPlacement;
        return p;
    }
    p.cost = best;
    if (best == known) {
        p.status = ProofStatus::Proved;
        detail::search(e, from, goal, true, knownWin, model, detail::kNoPath, state);
        detail::walkRoute<N>(e, knownWin, state, [&](typename E::Index, Dir) { ++p.steps; });
        return p;
    }
    // The last unchecked edge met walking the best open route back is the nearest the start.
    detail::search(e, from, goal, false, bestWin, model, detail::kNoPath, state);
    p.status = ProofStatus::NotYet;
    detail::walkRoute<N>(e, bestWin, state, [&](typename E::Index prev, Dir d) {
        ++p.steps;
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
    if (detail::flood(e, from, goal, true, true) == detail::kNoPath &&
        (mustAvoidStart || detail::flood(e, from, goal, true) == detail::kNoPath)) {
        return false;
    }
    // Walk back from the goal; the last step met is the one that leaves `from`.
    for (typename ExplorerT<N>::Index cur = goal; cur != from;) {
        const Dir d = static_cast<Dir>(e.seen[cur]);
        step = d;
        ExplorerT<N>::neighbour(cur, opposite(d), cur); // always inside the map
    }
    return true;
}

// A planned route: where explorerRouteNext() finds it in the planner's scratch.
struct TimedRoute {
    Window win = {};
    uint16_t state = 0;
};

// The cheapest route by `model` over checked edges, from where the map's robot stands, facing as it
// does, to `goal`, keeping out of the start tile as explorerRoute() does. Kept in the planner's
// scratch (`pred`) until the next plan or proof. False: no route, or the robot is on the goal.
template <uint8_t N>
inline bool explorerPlanRoute(ExplorerT<N> &e, typename ExplorerT<N>::Index goal,
                              const CostModel &model, bool mustAvoidStart, TimedRoute &route)
{
    if (e.pos == goal) {
        return false;
    }
    const Placements places = explorerPlacements(e, goal);
    bool reached = false;
    if (detail::cheapestChecked(e, places, e.pos, goal, model, e.heading, true, route.win,
                                route.state, reached) != detail::kNoPath) {
        return true;
    }
    return !mustAvoidStart &&
           detail::cheapestChecked(e, places, e.pos, goal, model, e.heading, false, route.win,
                                   route.state, reached) != detail::kNoPath;
}

// The step the planned route takes from where the robot stands. False: the robot is not on it, or a
// wall has been recorded on the rest of it: plan again.
template <uint8_t N>
inline bool explorerRouteNext(const ExplorerT<N> &e, const TimedRoute &route, Dir &step)
{
    bool found = false;
    bool cut = false;
    // Walked from the goal back, so every edge met before the robot's tile is still ahead of it.
    detail::walkRoute<N>(e, route.win, route.state, [&](typename ExplorerT<N>::Index prev, Dir d) {
        if (found) {
            return;
        }
        cut = cut || (e.cell[prev] & wallBit(d)) != 0;
        if (prev == e.pos) {
            found = true;
            step = d;
        }
    });
    return found && !cut;
}

// The step the planned route takes from `tile`, a tile on it (explorerRouteNext() is that from the
// robot's own). False: the route does not pass through `tile`.
template <uint8_t N>
inline bool explorerRouteStepFrom(const ExplorerT<N> &e, const TimedRoute &route,
                                  typename ExplorerT<N>::Index tile, Dir &step)
{
    bool found = false;
    detail::walkRoute<N>(e, route.win, route.state,
                         [&](typename ExplorerT<N>::Index prev, Dir d) {
                             if (prev == tile) {
                                 found = true;
                                 step = d;
                             }
                         });
    return found;
}

} // namespace maze
