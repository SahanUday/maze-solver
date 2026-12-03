// ============================================================================
//  mission/SectionA.h  --  Section A after the marker: explore what is left, prove that the path
//  from the start tile to the marker's tile is the shortest, and drive back to the marker's tile.
//  Pure logic, no hardware, no Arduino.h - testable under env:native.
//
//    Begin -> Explore -> Prove -> Return -> Back -> done   (Explore is skipped when nothing is
//    left, Back when the robot is on the marker's tile already)
//
//  It continues the map AExplore built (the robot standing on the marker's tile, the way out of it
//  marked a wall: MarkerExit.h), with the explorer in its walls-only mode: the search ends when
//  every tile it can reach has been entered. The proof is Prove.h's, shared with Section B, by tile
//  count; estimating time is #76. With `keepOutOfStart` the explorer never enters the start tile
//  (rules p.5 abort the attempt on a re-entry), so what lies only behind it stays unexplored and
//  the proof ends unproved (`proved` 0) when an edge there could still shorten the path.
//  docs/architecture/modules/section_a.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "Maze.h"
#include "mission/CellExplorer.h"
#include "mission/Fault.h"
#include "mission/Prove.h"
#include "motion/MotionTypes.h"
#include "sense/Perception.h"
#include "spec/fixed/Rules.h"

using SectionAMap = maze::ExplorerT<SECTION_A_SIZE_TILES>;

enum class AProvePhase : uint8_t { Begin, Explore, Prove, Return, Back };

// The proof's state (the step, the edge looked at, the length proved, the fault) is Prove.h's.
struct SectionA : ProveT<SECTION_A_SIZE_TILES> {
    AProvePhase phase = AProvePhase::Begin;
};

// The robot stands on the marker's tile, the stop it was asked for taken back by the caller's first
// step (sectionAProveStep).
inline void sectionAProveBegin(SectionA &sa)
{
    sa = SectionA{};
}

// One tick. `p` is the explorer's parameters with `wallsOnly` and, to keep out of the start tile,
// `keepOutOfStart` set by the caller. `marker` is the marker's tile. Done when the robot stands on
// it: the map is explored as far as it could be, the proof is over (`sa.proved` is the length, or 0
// if it ended unproved) and the way back is driven. Fault: `sa.fault` says why.
inline ProveStatus sectionAProveStep(SectionA &sa, CellExplorer &ce, const CellExplorerParams &p,
                                     SectionAMap::Index marker, const Perception &pc,
                                     MotionTarget &target)
{
    switch (sa.phase) {
        case AProvePhase::Begin: {
            maze::Dir next = maze::Dir::North;
            if (maze::explorerPlan(ce.map, next, p.keepOutOfStart)) {
                cellExplorerContinue(ce); // read the tile afresh, then explore on
                sa.phase = AProvePhase::Explore;
            } else {
                sa.phase = AProvePhase::Prove; // nothing left to explore
            }
            return ProveStatus::Running;
        }
        case AProvePhase::Explore:
            switch (cellExplorerStep(ce, p, ExploreInput{}, pc, target)) {
                case ExploreStatus::Running:
                    return ProveStatus::Running;
                case ExploreStatus::Explored:
                    sa.phase = AProvePhase::Prove;
                    return ProveStatus::Running;
                case ExploreStatus::Fault:
                    sa.fault = ce.fault;
                    return ProveStatus::Fault;
                case ExploreStatus::AtTarget:
                case ExploreStatus::Stopped:
                case ExploreStatus::Braked:
                    break; // not asked for
            }
            sa.fault = MissionFault::NoRoute;
            return ProveStatus::Fault;
        case AProvePhase::Prove: {
            const ProveStatus st = proveStep(sa, ce, p, marker, pc, target);
            if (st == ProveStatus::Done) {
                sa.phase = AProvePhase::Return;
                return ProveStatus::Running;
            }
            return st;
        }
        case AProvePhase::Return:
            if (ce.map.pos == marker) {
                return ProveStatus::Done; // standing on it: nothing to drive
            }
            cellExplorerClearStop(ce);
            cellExplorerDriveTo(ce, marker);
            sa.phase = AProvePhase::Back;
            return ProveStatus::Running;
        case AProvePhase::Back:
            switch (cellExplorerStep(ce, p, ExploreInput{}, pc, target)) {
                case ExploreStatus::Running:
                    return ProveStatus::Running;
                case ExploreStatus::AtTarget:
                    return ProveStatus::Done;
                case ExploreStatus::Fault:
                    sa.fault = ce.fault;
                    return ProveStatus::Fault;
                case ExploreStatus::Explored:
                case ExploreStatus::Stopped:
                case ExploreStatus::Braked:
                    break;
            }
            sa.fault = MissionFault::NoRoute;
            return ProveStatus::Fault;
    }
    sa.fault = MissionFault::NoRoute;
    return ProveStatus::Fault;
}
