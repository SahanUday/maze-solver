// ============================================================================
// mission/Prove.h  --  prove that the best known path from the start tile to a goal is the
// quickest possible, by driving to the unchecked edges that could shorten it. Shared by Section A
// and Section B. Pure logic, no hardware, no Arduino.h.
//
// Each round (lib/maze/Proof.h) is proved, or names an unchecked edge to look at. A look that
// records nothing `frontTries` times is taken as a wall.
// docs/architecture/modules/prove.md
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

// One tick of the proof towards `goal`. Done when the robot stands where the last round left it:
// proved, or the next look is out of reach.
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
            // The edge was chosen from the start tile's reach, but the robot drives from here: try
            // the edge's other side, else end unproved.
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
