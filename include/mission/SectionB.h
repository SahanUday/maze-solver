// ============================================================================
//  mission/SectionB.h  --  Section B's maze: explore from the entry tile until the finish is told,
//  then prove the path to it is the shortest. Pure logic, no hardware, no Arduino.h - testable
//  under env:native.
//
//    sectionBEnter()          begin the map on the entry tile (BEntry)
//    sectionBExploreStep()    explore until a stop source says "finish" (BExplore)
//    sectionBProveStep()      look at the edges that could still shorten the path (BProve)
//
//  The explorer is the same as Section A's, on the 17x17 start-relative map (ADR 0014, 0019). The
//  marker is not watched: the entry tile has one on it and it is not a goal. What says "finish" is
//  plugged in (FinishSource.h). The proof is Prove.h's, shared with Section A, by tile count
//  (lib/maze/Proof.h); estimating time is #76. docs/architecture/modules/section_b.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "Maze.h"
#include "mission/CellExplorer.h"
#include "mission/Fault.h"
#include "mission/FinishSource.h"
#include "mission/Prove.h"
#include "motion/MotionTypes.h"
#include "sense/Perception.h"
#include "spec/fixed/Rules.h"

using SectionBMap = maze::ExplorerT<SECTION_B_SIZE_TILES>;

enum class BStatus : uint8_t {
    Running,
    Done,  // explored and stopped on the finish, or the proof is over: proved, ended unproved
           // (`SectionB::proved` stays 0), or there was no finish
    Fault, // `SectionB::fault` says why
};

// The proof's state (the step, the edge looked at, the length proved, the fault) is Prove.h's.
struct SectionB : ProveT<SECTION_B_SIZE_TILES> {
    // The edge the robot came in through, closed on the map (sectionBEnter), and how many rescans
    // of the explorer have been seen: a rescan forgets every wall, so the closed edge is put back.
    bool closed = false;
    maze::Dir closedDir = maze::Dir::South;
    uint8_t rescansSeen = 0;

    // The finish is asked for only once the array has been off white since the exploring began: a
    // white run carried in from before (the line's board under the array at the hand-over) is not
    // the finish tile's. Perception::whiteRunMm is 0 once the white has been broken for good.
    bool finishArmed = false;

    bool finishKnown = false;
    SectionBMap::Index finish = 0; // the tile the robot stopped on when the finish was told
};

// Begin the map where the robot stands: North is its heading now. `closeBehind`: it came onto this
// tile through the bridge's opening, the edge behind it, which is no way into the maze. Marked a
// wall, so that the explorer never takes the tiles outside the maze for unvisited tiles to reach
// (the proof would otherwise drive out onto the board to look at an edge there). Without it, a
// robot placed on a tile has no way to tell the maze's edge: the fold of the map (#75) bounds that.
inline void sectionBEnter(SectionB &sb, CellExplorerB &ce, const MotionFeedback &fb,
                          bool closeBehind)
{
    cellExplorerStart(ce, fb);
    sb.closed = closeBehind;
    sb.finishArmed = false;
    sb.closedDir = maze::opposite(ce.map.heading);
    sb.rescansSeen = ce.rescans;
    if (closeBehind) {
        maze::markWall(ce.map, ce.map.pos, sb.closedDir);
    }
}

// One tick of the exploring. Done when the finish was told and the robot stands on its tile. With
// no finish source plugged in the search ends when every reachable tile has been entered, and no
// finish is known.
inline BStatus sectionBExploreStep(SectionB &sb, CellExplorerB &ce, const CellExplorerParams &p,
                                   const FinishSource &fs, const Perception &pc,
                                   MotionTarget &target)
{
    CellExplorerParams ep = p;
    ep.wallsOnly = p.wallsOnly || !finishPlugged(fs);

    // Told while stepping: stop on the tile being driven to, as the marker does in Section A. The
    // finish has to be told before the robot commits to the next tile, about 50 mm before the
    // finish tile's centre: told later, it stops one tile further on and `sb.finish` is wrong.
    if (pc.whiteRunMm <= 0.0f) {
        sb.finishArmed = true;
    }
    if (ce.phase == ExplorePhase::Step && !ce.stopHere && sb.finishArmed && finishTold(fs, pc)) {
        cellExplorerStopHere(ce);
    }
    const ExploreInput in;
    const ExploreStatus st = cellExplorerStep(ce, ep, in, pc, target);
    if (ce.rescans != sb.rescansSeen) {
        sb.rescansSeen = ce.rescans; // the walls were forgotten: the way in is a wall still
        if (sb.closed) {
            maze::markWall(ce.map, SectionBMap::kStart, sb.closedDir);
        }
    }
    switch (st) {
        case ExploreStatus::Running:
            return BStatus::Running;
        case ExploreStatus::Stopped:
            sb.finish = ce.map.pos;
            sb.finishKnown = true;
            return BStatus::Done;
        case ExploreStatus::Explored:
        case ExploreStatus::AtTarget:
        case ExploreStatus::Braked:
            return BStatus::Done;
        case ExploreStatus::Fault:
            sb.fault = ce.fault;
            return BStatus::Fault;
    }
    sb.fault = MissionFault::NoRoute;
    return BStatus::Fault;
}

// One tick of the proof (Prove.h) of the path from the entry tile to the finish. Done when the
// proof is over (`sb.proved` is the length, or 0 if it ended unproved), or there is no finish to
// prove.
inline BStatus sectionBProveStep(SectionB &sb, CellExplorerB &ce, const CellExplorerParams &p,
                                 const Perception &pc, MotionTarget &target)
{
    if (!sb.finishKnown) {
        return BStatus::Done; // nothing to prove
    }
    switch (proveStep(sb, ce, p, sb.finish, pc, target)) {
        case ProveStatus::Running:
            return BStatus::Running;
        case ProveStatus::Done:
            return BStatus::Done;
        case ProveStatus::Fault:
            return BStatus::Fault; // `sb.fault` says why
    }
    sb.fault = MissionFault::NoRoute;
    return BStatus::Fault;
}
