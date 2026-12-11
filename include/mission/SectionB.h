// ============================================================================
// mission/SectionB.h  --  Section B's maze. Pure logic, no hardware, no Arduino.h.
//
//   sectionBEnter()         begin the map on the entry tile (BEntry)
//   sectionBExploreStep()   explore until the finish is told (BExplore)
//   sectionBProveStep()     look at the edges that could still shorten the path (BProve)
//
// Same explorer as Section A, on the 17x17 start-relative map (ADR 0014, 0019).
// docs/architecture/modules/section_b.md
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

struct SectionB : ProveT<SECTION_B_SIZE_TILES> {
    // The entry edge, closed on the map; a rescan forgets walls, so it is put back.
    bool closed = false;
    maze::Dir closedDir = maze::Dir::South;
    uint8_t rescansSeen = 0;

    // The finish is asked for only once the array has been off white: white carried in from the
    // line's board is not the finish.
    bool finishArmed = false;

    bool finishKnown = false;
    SectionBMap::Index finish = 0; // the tile the robot stopped on when the finish was told
};

// Begin the map where the robot stands. `closeBehind`: mark the bridge's opening behind as a
// wall, so the explorer never goes out through it.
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

// One tick of the exploring. Done when the robot stands on the told finish.
inline BStatus sectionBExploreStep(SectionB &sb, CellExplorerB &ce, const CellExplorerParams &p,
                                   const FinishSource &fs, const Perception &pc,
                                   MotionTarget &target)
{
    CellExplorerParams ep = p;
    ep.wallsOnly = p.wallsOnly || !finishPlugged(fs);

    // Stop on the tile being driven to. The finish must be told before the robot commits to the
    // next tile, or `sb.finish` is wrong.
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

// One tick of the proof. `sb.proved` is the length, or 0 if it ended unproved.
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
