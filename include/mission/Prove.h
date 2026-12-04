// ============================================================================
//  mission/Prove.h  --  prove that the best known path from the start tile to a goal tile is the
//  shortest it can be, by driving to the edges that could still shorten it and looking at them.
//  Generic in the maze size, so Section A (4x4, goal: the marker's tile) and Section B (9x9, goal:
//  the finish) share one loop. Pure logic, no hardware, no Arduino.h - testable under env:native.
//
//  Each round reads the map (lib/maze/Proof.h, costed by the route cost of
//  spec/tuning/RoutePlan.h): proved, or an unchecked edge on the cheapest open route. The robot
//  drives over checked edges to a tile beside that edge and, if arriving has not checked the edge,
//  faces it and stands to read it. A wall seen on the way that cuts the route makes it choose
//  again. A look that records nothing (no echo either way) is tried `frontTries` times, then the
//  edge is taken as a wall, as the explorer takes a silent front. With `keepOutOfStart` a look that
//  can be reached only through the start tile is not driven to: the proof ends unproved.
//  docs/architecture/modules/prove.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "Maze.h"
#include "Proof.h"
#include "mission/CellExplorer.h"
#include "mission/Fault.h"
#include "motion/MotionTypes.h"
#include "sense/Perception.h"

enum class ProveStatus : uint8_t {
    Running,
    Done,  // proved, or ended unproved (`proved` stays 0): out of reach, or the map fits no maze
    Fault, // `fault` says why
};

// Where the proof is: reading the map, driving to the tile of an unchecked edge, or turning to it.
enum class ProveStep : uint8_t { Check, Go, Look };

template <uint8_t N> struct ProveT {
    ProveStep step = ProveStep::Check;
    bool looked = false; // lookTile and lookDir hold the edge the last look was for
    typename maze::ExplorerT<N>::Index lookTile = 0;
    maze::Dir lookDir = maze::Dir::North;
    uint8_t lookTries = 0; // looks at that edge that recorded nothing
    uint16_t proved = 0;   // the proved path's length in tiles (0 until proved)
    uint16_t looks = 0;    // edges looked at for the proof
    MissionFault fault = MissionFault::None;
};

// One tick of the proof of the path from the map's start tile to `goal`. Done when the robot stands
// where the last round left it: proved, or the next look is out of reach.
template <uint8_t N>
inline ProveStatus proveStep(ProveT<N> &pr, CellExplorerT<N> &ce, const CellExplorerParams &p,
                             typename maze::ExplorerT<N>::Index goal, const Perception &pc,
                             MotionTarget &target)
{
    using Map = maze::ExplorerT<N>;
    switch (pr.step) {
        case ProveStep::Check: {
            const maze::Proof proof =
                maze::explorerProof(ce.map, Map::kStart, goal, maze::kRouteCost);
            if (proof.status == maze::ProofStatus::NoPlacement) {
                return ProveStatus::Done; // the map fits no maze: nothing is claimed
            }
            if (proof.status == maze::ProofStatus::NoRoute) {
                pr.fault = MissionFault::NoRoute;
                return ProveStatus::Fault;
            }
            if (proof.status == maze::ProofStatus::Proved) {
                pr.proved = proof.steps;
                return ProveStatus::Done;
            }
            typename Map::Index tile = static_cast<typename Map::Index>(proof.lookTile);
            maze::Dir dir = proof.lookDir;
            // The proof chose the edge by what is reachable from the start tile, but the robot
            // drives from where it stands. With no checked way from here to that side of the edge,
            // look at it from its other side; with none to either, end the proof unproved.
            maze::Dir first;
            if (tile != ce.map.pos &&
                !maze::explorerRoute(ce.map, ce.map.pos, tile, first, p.keepOutOfStart)) {
                typename Map::Index other = 0;
                if (!Map::neighbour(tile, dir, other) ||
                    (other != ce.map.pos &&
                     !maze::explorerRoute(ce.map, ce.map.pos, other, first, p.keepOutOfStart))) {
                    return ProveStatus::Done;
                }
                tile = other;
                dir = maze::opposite(dir);
            }
            if (pr.looked && tile == pr.lookTile && dir == pr.lookDir) {
                if (++pr.lookTries >= p.frontTries) {
                    maze::markWall(ce.map, tile, dir); // nothing answers: a wall
                    pr.looked = false;
                    pr.lookTries = 0;
                    return ProveStatus::Running;
                }
            } else {
                pr.lookTries = 0;
            }
            pr.looked = true;
            pr.lookTile = tile;
            pr.lookDir = dir;
            ++pr.looks;
            cellExplorerClearStop(ce);
            cellExplorerDriveTo(ce, tile);
            pr.step = ProveStep::Go;
            return ProveStatus::Running;
        }
        case ProveStep::Go:
        case ProveStep::Look: {
            const ExploreInput in;
            switch (cellExplorerStep(ce, p, in, pc, target)) {
                case ExploreStatus::Running:
                    return ProveStatus::Running;
                case ExploreStatus::AtTarget:
                    break;
                case ExploreStatus::Fault:
                    if (ce.fault == MissionFault::TargetUnreachable) {
                        ce.fault = MissionFault::None; // a wall seen on the way: choose again
                        pr.step = ProveStep::Check;
                        return ProveStatus::Running;
                    }
                    pr.fault = ce.fault;
                    return ProveStatus::Fault;
                case ExploreStatus::Explored:
                case ExploreStatus::Stopped:
                case ExploreStatus::Braked:
                    pr.fault = MissionFault::NoRoute; // not reachable in the target mode
                    return ProveStatus::Fault;
            }
            if (pr.step == ProveStep::Go && ce.map.heading != pr.lookDir &&
                (ce.map.cell[ce.map.pos] & maze::checkedBit(pr.lookDir)) == 0) {
                cellExplorerBeginTurn(ce, pc.motion, pr.lookDir); // then Sense reads the edge
                pr.step = ProveStep::Look;
            } else {
                pr.step = ProveStep::Check;
            }
            return ProveStatus::Running;
        }
    }
    pr.fault = MissionFault::NoRoute;
    return ProveStatus::Fault;
}
