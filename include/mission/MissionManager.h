// ============================================================================
// MissionManager.h  --  the run, part by part. Pure logic, no hardware.
//
//   WaitStart -> Running (the parts from `first` to `last`) -> Done; any -> Fault
//
// The manager moves on when a part ends and makes the one motionControlStep() call; a part only
// fills a MotionTarget. Done: the next part begins on the next tick. HandOver: it acts in the
// same tick, so nothing stops in between. No run ends on time. Parts: Parts.h.
// docs/architecture/modules/mission_manager.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "mission/BridgeEntry.h"
#include "mission/CellExplorer.h"
#include "mission/Fault.h"
#include "mission/MarkerExit.h"
#include "mission/Prove.h"
#include "mission/MissionParams.h"
#include "mission/Parts.h"
#include "mission/RunStart.h"
#include "mission/SectionB.h"
#include "motion/DriveCommand.h"
#include "motion/LineFollow.h"
#include "motion/LineProfile.h"
#include "motion/MotionControl.h"
#include "sense/Perception.h"
#include "spec/tuning/Run.h"

// The status line's phase numbers: add new ones last so the older numbers stay.
enum class MissionPhase : uint8_t {
    WaitStart,
    Sense,
    Turn,
    Step,
    Done,
    Fault,
    Approach,
    Line,
    BackOut, // reversing instead of turning round (CellExplorer.h)
};

enum class RunStage : uint8_t { WaitStart, Running, Done, Fault };

struct MissionManager {
    MissionPhase phase = MissionPhase::WaitStart; // as the status line numbers it
    MissionFault fault = MissionFault::None;
    RunStage stage = RunStage::WaitStart;
    Part part = Part::AExplore;     // running, or the last one that ran
    Part lastPart = Part::AExplore; // where this run ends, once started
    RunStart start;

    CellExplorer explore;                // Section A's map: AExplore, AProve and AExit
    ProveT<SECTION_A_SIZE_TILES> proveA; // Section A's proof (Prove.h), as Section B has its own
    CellExplorerB exploreB;              // Section B's map: BEntry, BExplore and BProve
    SectionB sectionB;
    MarkerExit marker;
    LineFollow line;
    // The line's record, from this run or read with the kept maps, and where the line part began.
    LineProfileRec lineRec;
    // A recorded sharp corner driven as one planned arc, and the last corner taken (each once).
    Arc lineArc;
    bool lineArcOn = false;
    float lineCornerDoneMm = -1.0e9f;
    BridgeEntry entry;
    bool entering = false; // BEntry is driving from the line's end onto the tile
    // The safe run is looking for a way on the kept map, and whether it has had to forget walls.
    bool rerouting = false;
    bool wallsForgotten = false;
    MotionControl control;
};

inline void missionReset(MissionManager &ms)
{
    ms = MissionManager{};
    cellExplorerReset(ms.explore);
    cellExplorerReset(ms.exploreB);
    motionControlReset(ms.control);
}

inline void missionFail(MissionManager &ms, MissionFault code)
{
    ms.stage = RunStage::Fault;
    ms.phase = MissionPhase::Fault;
    ms.fault = code;
}

// Degrees to subtract from the gyro heading, once (StepCell.h).
inline float missionTakeHeadingFix(MissionManager &ms)
{
    const float fix = ms.explore.headingFixDeg + ms.exploreB.headingFixDeg;
    ms.explore.headingFixDeg = 0.0f;
    ms.exploreB.headingFixDeg = 0.0f;
    return fix;
}

namespace mission_detail
{

enum class PartStatus : uint8_t {
    Running,
    Done,     // the next part begins on the next tick
    HandOver, // ended while moving on: the next part acts in this tick
    Fault,    // `fault` says why
};

inline MissionPhase explorePhase(ExplorePhase ph)
{
    switch (ph) {
        case ExplorePhase::Sense:
            return MissionPhase::Sense;
        case ExplorePhase::Turn:
            return MissionPhase::Turn;
        case ExplorePhase::Step:
            return MissionPhase::Step;
        case ExplorePhase::BackOut:
            return MissionPhase::BackOut;
        case ExplorePhase::Arc:
            return MissionPhase::Step; // a corner taken at speed is a move, not a stop and a turn
    }
    return MissionPhase::Fault;
}

inline MissionPhase phaseOf(const MissionManager &ms)
{
    switch (ms.stage) {
        case RunStage::WaitStart:
            return MissionPhase::WaitStart;
        case RunStage::Running:
            switch (ms.part) {
                case Part::AExplore:
                    // Standing on the marker's tile, reading the three edges for the way out.
                    return ms.marker.standing ? MissionPhase::Sense
                                              : explorePhase(ms.explore.phase);
                case Part::AProve:
                    return explorePhase(ms.explore.phase);
                case Part::AExit:
                    switch (ms.marker.phase) {
                        case ExitPhase::Stand:
                            return MissionPhase::Sense;
                        case ExitPhase::Turn:
                            return MissionPhase::Turn;
                        case ExitPhase::Approach:
                            return MissionPhase::Approach;
                        case ExitPhase::Return:
                            return explorePhase(ms.explore.phase);
                    }
                    break;
                case Part::Line:
                    return MissionPhase::Line;
                case Part::BEntry:
                    return ms.entering ? MissionPhase::Approach : explorePhase(ms.exploreB.phase);
                case Part::BExplore:
                case Part::BProve:
                    return explorePhase(ms.exploreB.phase);
            }
            break;
        case RunStage::Done:
            return MissionPhase::Done;
        case RunStage::Fault:
            break;
    }
    return MissionPhase::Fault;
}

// The run's first and last part; false if the selection cannot run. Without a marker to find
// the run ends with AExplore. A kept run has no exploring and no proof: it ends at BExplore.
inline bool resolveRange(const MissionParams &p, Part &first, Part &last)
{
    first = p.parts.first;
    Part cap = p.parts.last;
    if (!partBuilt(first)) {
        return false;
    }
    if (p.kept != KeptMode::Off) {
        if (first == Part::AExplore || first == Part::AProve || first == Part::BProve) {
            return false;
        }
        if (static_cast<uint8_t>(cap) > static_cast<uint8_t>(Part::BExplore)) {
            cap = Part::BExplore;
        }
    } else if (!partStartsAlone(first)) {
        return false;
    }
    if (p.wallsOnly && static_cast<uint8_t>(cap) > static_cast<uint8_t>(Part::AExplore)) {
        cap = Part::AExplore;
    }
    return partLastBuilt(cap, last) && static_cast<uint8_t>(last) >= static_cast<uint8_t>(first);
}

inline void beginApproach(MissionManager &ms, const MissionParams &p, const MotionFeedback &fb)
{
    markerExitBeginApproach(ms.marker, p, fb, cellExplorerHeadingRef(ms.explore));
}

// For Section A's parts that may not cross the start tile.
inline CellExplorerParams proveParams(const MissionParams &p)
{
    CellExplorerParams ep = p;
    ep.keepOutOfStart = p.proveKeepsOutOfStart;
    return ep;
}

// Back to the marker's tile if elsewhere, face the way out and drive over the strip and gap.
inline void beginExit(MissionManager &ms, const MissionParams &p, const MotionFeedback &fb)
{
    if (ms.explore.map.pos != ms.marker.tile) {
        ms.marker.phase = ExitPhase::Return;
        cellExplorerClearStop(ms.explore);
        if (p.kept == KeptMode::Off) {
            cellExplorerDriveTo(ms.explore, ms.marker.tile);
        } else {
            // A kept run starts on the start tile: the safe run checks the walls there against the
            // map.
            cellExplorerDriveKept(ms.explore, ms.marker.tile, p.kept == KeptMode::Fast,
                                  p.kept == KeptMode::Safe, p.arcIntoMarker);
            if (p.rollOffMarker) {
                cellExplorerRollOut(ms.explore, ms.marker.exitDir, p.approachSpeedMmS);
            }
        }
    } else if (ms.explore.map.heading == ms.marker.exitDir) {
        beginApproach(ms, p, fb);
    } else {
        ms.marker.sideExit = true;
        ms.marker.phase = ExitPhase::Turn;
        cellExplorerBeginTurn(ms.explore, fb, ms.marker.exitDir);
    }
}

// Whether the kept route from the entry tile begins straight on, so the robot can roll into it.
inline bool keptFirstStepAhead(CellExplorerB &ce, const MissionParams &p, uint16_t finish)
{
    maze::Dir step = maze::Dir::South;
    const auto goal = static_cast<SectionBMap::Index>(finish);
    return ce.map.pos == SectionBMap::kStart && ce.map.heading == maze::Dir::North &&
           cell_explorer_detail::quickestStep(ce, p, goal, true, step) && step == maze::Dir::North;
}

inline void partBegin(MissionManager &ms, Part next, const MissionParams &p,
                      const MotionFeedback &fb)
{
    const Part before = ms.part;
    ms.part = next;
    ms.rerouting = false;
    ms.wallsForgotten = false;
    switch (next) {
        case Part::AExplore:
            cellExplorerStart(ms.explore, fb);
            break;
        case Part::AProve:
            ms.proveA = ProveT<SECTION_A_SIZE_TILES>{};
            break;
        case Part::AExit:
            if (!ms.marker.exitKnown) {
                break; // runAExit() refuses: the exploring never found the way out
            }
            if (p.kept != KeptMode::Off) {
                cellExplorerStart(ms.explore, fb); // the kept map, from the start tile
            }
            beginExit(ms, p, fb);
            break;
        case Part::Line:
            lineFollowBegin(ms.line, fb, true);
            lineFollowStartZone(ms.line, fb,
                                before == Part::AExit ? ms.marker.approach.headingRefDeg
                                                      : fb.headingDeg);
            ms.lineArcOn = false;
            ms.lineCornerDoneMm = -1.0e9f;
            if (lineProfileUsable(ms.lineRec.profile, p.lineUse)) {
                ms.lineRec.startMm = fb.distMm;
            } else {
                lineProfileRecBegin(ms.lineRec, fb.distMm, fb.headingDeg);
            }
            ms.entry = BridgeEntry{}; // marker B is watched for from here on (runLine)
            break;
        case Part::BEntry:
            if (before == Part::Line && ms.line.mode == LineFollow::Mode::OnFloor) {
                // Off the board: on to the tile's centre along the line's last heading (runBEntry).
                ms.entry.rollThrough =
                    p.rollIntoB && keptFirstStepAhead(ms.exploreB, p, ms.sectionB.finish);
                bridgeEntryBegin(ms.entry, p.entry, fb, ms.line.floorFromMm,
                                 bridgeEntrySquare(ms.line.holdHeadingDeg, ms.explore.h0));
                ms.entering = true;
            } else {
                // Placed on the entry tile, the bridge's opening behind it.
                sectionBEnter(ms.sectionB, ms.exploreB, fb, true);
                ms.entering = false;
            }
            break;
        case Part::BExplore:
            // After BEntry the map is begun; placed here alone, it begins where the robot stands.
            if (before != Part::BEntry) {
                sectionBEnter(ms.sectionB, ms.exploreB, fb, false);
            }
            if (p.kept != KeptMode::Off) {
                // The finish and the map are the kept ones: drive there over its checked edges.
                cellExplorerDriveKept(ms.exploreB, ms.sectionB.finish, p.kept == KeptMode::Fast,
                                      p.kept == KeptMode::Safe, p.arcIntoFinish);
            }
            break;
        case Part::BProve:
            break; // carries on the map and the finish BExplore left
    }
}

// Section A, until the marker is told. The robot always stops on the marker's tile, reads the
// three edges for the way out, marks that edge a wall and keeps its direction.
inline PartStatus runAExplore(MissionManager &ms, const MissionParams &p, const Perception &pc,
                              MotionTarget &target)
{
    const MotionFeedback &fb = pc.motion;
    if (ms.marker.standing) {
        const maze::Dir front = ms.explore.map.heading;
        const maze::Dir left = maze::turnLeft(front);
        const maze::Dir right = maze::turnRight(front);
        const ExitChoice c = markerExitStandStep(
            ms.marker, pc, p.step.wall, p.senseMs, p.dtMs, cellExplorerEdgeToNew(ms.explore, front),
            cellExplorerEdgeToNew(ms.explore, left), cellExplorerEdgeToNew(ms.explore, right));
        if (c == ExitChoice::Wait) {
            return PartStatus::Running;
        }
        if (c == ExitChoice::NoWay) {
            ms.fault = MissionFault::NoLine; // no way out of the tile
            return PartStatus::Fault;
        }
        const maze::Dir out =
            c == ExitChoice::Front ? front : (c == ExitChoice::Left ? left : right);
        maze::markWall(ms.explore.map, ms.explore.map.pos, out);
        markerExitFound(ms.marker, out);
        return PartStatus::Done;
    }

    // The marker is told only while stepping, and only with a calibration. The stop brakes at once:
    // the step may already be rolling through the centre.
    ExploreInput in;
    in.brakeOnStop = true;
    float lateCentreMm = 0.0f;
    const bool looking =
        !p.wallsOnly && ms.explore.phase == ExplorePhase::Step && !ms.marker.atMarker;
    if (looking && markerWatch(ms.marker, pc, p.pattern)) {
        cellExplorerStopHere(ms.explore);
    } else if (looking) {
        in.lateStopOffer = markerPending(ms.marker, fb, p.pattern, lateCentreMm);
        in.creepOffer = markerUnderWay(ms.marker, p.pattern, in.creepToMm);
    }

    const ExploreStatus st = cellExplorerStep(ms.explore, p, in, pc, target);
    if (ms.explore.lateTaken) {
        ms.explore.lateTaken = false;
        markerTaken(ms.marker, lateCentreMm);
    }
    switch (st) {
        case ExploreStatus::Running:
            return PartStatus::Running;
        case ExploreStatus::Explored: // every reachable tile has been entered
        case ExploreStatus::AtTarget: // Section A's parts never drive to a target (AProve does)
            return PartStatus::Done;
        case ExploreStatus::Stopped: // stopped on the centre it was heading for
        case ExploreStatus::Braked:  // braked where the marker was told, about on the centre
            markerTileKeep(ms.marker, ms.explore.map.pos);
            markerExitBeginStand(ms.marker);
            return PartStatus::Running;
        case ExploreStatus::Fault:
            ms.fault = ms.explore.fault;
            return PartStatus::Fault;
    }
    return PartStatus::Fault;
}

// Section A's proof (Prove.h): look at the edges that could still shorten the path, and end where
// the last look left the robot.
inline PartStatus runAProve(MissionManager &ms, const MissionParams &p, const Perception &pc,
                            MotionTarget &target)
{
    switch (proveStep(ms.proveA, ms.explore, proveParams(p), ms.marker.tile, pc, target)) {
        case ProveStatus::Running:
            return PartStatus::Running;
        case ProveStatus::Done:
            return PartStatus::Done;
        case ProveStatus::Fault:
            ms.fault = ms.proveA.fault;
            return PartStatus::Fault;
    }
    return PartStatus::Fault;
}

// One tick of a drive to a chosen tile (AExit's way back, a kept run's way to the finish). If a
// wall the safe run finds leaves no way, it looks at unchecked edges (Prove.h); if even those
// cannot make one, it forgets all walls once, keeping the edge `shutDir` of `shutTile`.
template <uint8_t N>
inline PartStatus driveToStep(MissionManager &ms, CellExplorerT<N> &ce, ProveT<N> &look,
                              const CellExplorerParams &ep, KeptMode kept,
                              typename maze::ExplorerT<N>::Index goal,
                              typename maze::ExplorerT<N>::Index shutTile, maze::Dir shutDir,
                              const Perception &pc, MotionTarget &target)
{
    if (ms.rerouting) {
        // Between looks the robot stands: is there a way now?
        if (look.step == ProveStep::Check &&
            (ce.map.pos == goal || maze::explorerPlanRoute(ce.map, goal, maze::kRouteCost,
                                                           ep.keepOutOfStart, ce.route))) {
            ms.rerouting = false;
            cellExplorerDriveKept(ce, goal, false, false);
            return PartStatus::Running;
        }
        switch (proveStep(look, ce, ep, goal, pc, target)) {
            case ProveStatus::Running:
                return PartStatus::Running;
            case ProveStatus::Done:
                ms.fault = MissionFault::TargetUnreachable; // nothing left to look at
                return PartStatus::Fault;
            case ProveStatus::Fault:
                break;
        }
        if (look.fault == MissionFault::NoRoute && !ms.wallsForgotten) {
            ms.wallsForgotten = true;
            maze::explorerForgetWalls(ce.map);
            maze::markWall(ce.map, shutTile, shutDir);
            look = ProveT<N>{};
            return PartStatus::Running;
        }
        ms.fault = look.fault;
        return PartStatus::Fault;
    }
    switch (cellExplorerStep(ce, ep, ExploreInput{}, pc, target)) {
        case ExploreStatus::Running:
            return PartStatus::Running;
        case ExploreStatus::AtTarget:
            return PartStatus::Done;
        case ExploreStatus::Fault:
            if (kept == KeptMode::Safe && ce.fault == MissionFault::TargetUnreachable) {
                ce.fault = MissionFault::None;
                look = ProveT<N>{};
                ms.rerouting = true;
                return PartStatus::Running;
            }
            ms.fault = ce.fault;
            return PartStatus::Fault;
        case ExploreStatus::Explored:
        case ExploreStatus::Stopped:
        case ExploreStatus::Braked:
            break; // not asked for in the drive-to-tile mode
    }
    ms.fault = MissionFault::NoRoute;
    return PartStatus::Fault;
}

// Back to the marker's tile, turn to the way out, drive over the gap. HandOver at the line.
inline PartStatus runAExit(MissionManager &ms, const MissionParams &p, const Perception &pc,
                           MotionTarget &target)
{
    const MotionFeedback &fb = pc.motion;
    switch (ms.marker.phase) {
        case ExitPhase::Stand:
            break; // the way out was not told: AExplore never ran (partBegin kept the phase)
        case ExitPhase::Return: {
            const PartStatus ds =
                driveToStep(ms, ms.explore, ms.proveA, proveParams(p), p.kept, ms.marker.tile,
                            ms.marker.tile, ms.marker.exitDir, pc, target);
            if (ds != PartStatus::Done) {
                return ds;
            }
            beginExit(ms, p, fb); // on the marker's tile: face the way out
            return PartStatus::Running;
        }
        case ExitPhase::Turn: {
            const TurnStatus ts = cellExplorerTurnStep(ms.explore, p, fb, target);
            if (ts == TurnStatus::Fault) {
                ms.fault = ms.explore.fault;
                return PartStatus::Fault;
            }
            if (ts == TurnStatus::Done) {
                beginApproach(ms, p, fb); // facing the open edge: out of the maze
            }
            return PartStatus::Running;
        }
        case ExitPhase::Approach: {
            const ApproachStatus as =
                markerExitApproachStep(ms.marker, p, p.step.plan, pc, p.dtMs, target);
            if (as == ApproachStatus::HandOver) {
                return PartStatus::HandOver;
            }
            if (as == ApproachStatus::NoLine) {
                ms.fault = MissionFault::NoLine;
                return PartStatus::Fault;
            }
            return PartStatus::Running;
        }
    }
    ms.fault = MissionFault::BadConfig;
    return PartStatus::Fault;
}

// HandOver where the board ends on Section B's floor; Done when the line ends on white.
inline PartStatus runLine(MissionManager &ms, const MissionParams &p, const Perception &pc,
                          MotionTarget &target)
{
    LineParams lp = p.line;
    const float along = pc.motion.distMm - ms.lineRec.startMm;
    // Only an earlier run's record, and only as far as it reaches.
    const bool kept = !ms.lineRec.on && lineProfileUsable(ms.lineRec.profile, p.lineUse) &&
                      along < lineProfileLengthMm(ms.lineRec.profile);
    LineCorner corner;
    const bool inCorner = kept &&
                          lineProfileCornerAhead(ms.lineRec.profile, p.lineUse, along, corner) &&
                          lineProfileInPlanned(corner, p.lineUse, along);
    const bool planned = inCorner && corner.atMm > ms.lineCornerDoneMm;
    if (ms.lineArcOn) {
        if (arcStep(ms.lineArc, p.step.plan, pc.motion, p.dtMs, target) == MoveStatus::Running) {
            return PartStatus::Running;
        }
        // Round (or held up): the line follower takes over, the line on the corner's side.
        ms.lineArcOn = false;
        lineFollowBegin(ms.line, pc.motion, true);
        ms.line.side = ms.lineArc.sweepDeg < 0.0f ? -1.0f : 1.0f;
    } else if (planned) {
        // The array tells the corner (the line runs off or is gone): start the arc where the axle
        // is one radius short of it.
        const float side = corner.turnDeg < 0.0f ? -1.0f : 1.0f;
        if ((pc.line.onLine && pc.line.errMm * side >= p.lineUse.planTriggerErrMm) ||
            pc.line.allWhite) {
            ms.lineCornerDoneMm = corner.atMm;
            const float wait = IR_ARRAY_FORWARD_OFFSET_MM - p.lineUse.planRadiusMm;
            arcBegin(ms.lineArc, pc.motion.distMm + (wait > 0.0f ? wait : 0.0f), pc.motion.distMm,
                     ms.line.refSpeedMmS, p.lineUse.planSpeedMmS, p.lineUse.planRadiusMm,
                     pc.motion.headingDeg, corner.turnDeg, p.lineUse.planRampFrac);
            ms.lineArcOn = true;
            arcStep(ms.lineArc, p.step.plan, pc.motion, p.dtMs, target);
            return PartStatus::Running;
        }
    }
    if (kept) {
        const float vMax = p.lineUse.straightMmS > 0.0f ? p.lineUse.straightMmS : lp.speedMmS;
        lp.speedMmS = lineProfileSpeedCap(ms.lineRec.profile, p.lineUse, along, vMax);
        if (planned || lineProfileCornerRate(ms.lineRec.profile, p.lineUse, along, 1.0f) != 0.0f) {
            // A known corner: the line is far off in it and the speed is already held down.
            lp.slowdownErrMm = 0.0f;
        }
    } else {
        lineProfileRecPut(ms.lineRec, pc.motion.distMm, pc.motion.headingDeg);
    }
    const LineStatus ls =
        lineFollowStep(ms.line, lp, pc.motion, pc.line, pc.floor, pc.inclineCounts, p.dtMs, target);
    // Not in a planned corner's window: the record may still show it, and it would be turned again.
    if (kept && !inCorner && ls == LineStatus::Following && pc.line.onLine) {
        // Turn into the bend before the array sees it; the line steering corrects the rest.
        target.headingRefDeg = headingWrapDeg(
            target.headingRefDeg + lineProfileSteerAhead(ms.lineRec.profile, p.lineUse, along));
        // A corner: turn at its rate, and let the inner wheel slow as far as that takes.
        const float rate =
            lineProfileCornerRate(ms.lineRec.profile, p.lineUse, along, target.speedRefMmS);
        if (rate != 0.0f) {
            target.yawRateRefDps = rate;
            target.rolling = true;
            target.forwardOnly = false;
        }
    }
    if (ls != LineStatus::Searching) { // as marker A: a length along the path, not a pivot's sweep
        bridgeEntryWatch(ms.entry, p.pattern, pc);
    }
    // The IR array may miss the board's end: both side walls, off the line, are Section B too.
    const bool walls = bridgeEntryWalls(ms.entry, p.entry, pc);
    if (walls && !pc.line.onLine && ls != LineStatus::OnFloor) {
        ms.line.mode = LineFollow::Mode::OnFloor;
        ms.line.floorFromMm = ms.entry.wallsFromMm;
        return PartStatus::HandOver;
    }
    switch (ls) {
        case LineStatus::Lost:
            ms.fault = MissionFault::LineLost;
            return PartStatus::Fault;
        case LineStatus::OnFloor:
            return PartStatus::HandOver;
        case LineStatus::Ended:
            return PartStatus::Done;
        case LineStatus::Following:
        case LineStatus::Searching:
            break;
    }
    return PartStatus::Running;
}

// From the line: drive to the tile's centre and begin the map there. Placed on the tile: the map
// was begun in partBegin().
inline PartStatus runBEntry(MissionManager &ms, const MissionParams &p, const Perception &pc,
                            MotionTarget &target)
{
    if (!ms.entering) {
        return PartStatus::Done;
    }
    const EntryStatus st =
        bridgeEntryStep(ms.entry, p.entry, p.pattern, p.step.wall, p.step.plan, pc, p.dtMs, target);
    switch (st) {
        case EntryStatus::Running:
            return PartStatus::Running;
        case EntryStatus::Done:
        case EntryStatus::RolledIn: {
            ms.entering = false;
            // Map North is the way the robot drove in, not how far centring has it turned here.
            MotionFeedback square = pc.motion;
            square.headingDeg = ms.entry.drive.headingRefDeg;
            sectionBEnter(ms.sectionB, ms.exploreB, square, true);
            // Rolling in, Section B's first step begins in this tick.
            return st == EntryStatus::RolledIn ? PartStatus::HandOver : PartStatus::Done;
        }
        case EntryStatus::NoMarker:
            ms.fault = MissionFault::NoMarker;
            return PartStatus::Fault;
        case EntryStatus::Stuck:
            break;
    }
    ms.fault = MissionFault::StuckStep;
    return PartStatus::Fault;
}

inline PartStatus fromB(MissionManager &ms, BStatus st)
{
    switch (st) {
        case BStatus::Running:
            return PartStatus::Running;
        case BStatus::Done:
            return PartStatus::Done;
        case BStatus::Fault:
            ms.fault = ms.sectionB.fault;
            return PartStatus::Fault;
    }
    return PartStatus::Fault;
}

inline PartStatus runBExplore(MissionManager &ms, const MissionParams &p, const Perception &pc,
                              MotionTarget &target)
{
    if (p.kept != KeptMode::Off) {
        // The map's North is the way the robot came in: the bridge is behind it.
        return driveToStep(ms, ms.exploreB, ms.sectionB, p, p.kept, ms.sectionB.finish,
                           SectionBMap::kStart, maze::Dir::South, pc, target);
    }
    return fromB(ms, sectionBExploreStep(ms.sectionB, ms.exploreB, p, p.finish, pc, target));
}

// After the finish: look at the edges that could still shorten the path.
inline PartStatus runBProve(MissionManager &ms, const MissionParams &p, const Perception &pc,
                            MotionTarget &target)
{
    return fromB(ms, sectionBProveStep(ms.sectionB, ms.exploreB, p, pc, target));
}

inline PartStatus runPart(MissionManager &ms, const MissionParams &p, const Perception &pc,
                          MotionTarget &target)
{
    switch (ms.part) {
        case Part::AExplore:
            return runAExplore(ms, p, pc, target);
        case Part::AProve:
            return runAProve(ms, p, pc, target);
        case Part::AExit:
            return runAExit(ms, p, pc, target);
        case Part::Line:
            return runLine(ms, p, pc, target);
        case Part::BEntry:
            return runBEntry(ms, p, pc, target);
        case Part::BExplore:
            return runBExplore(ms, p, pc, target);
        case Part::BProve:
            return runBProve(ms, p, pc, target);
    }
    ms.fault = MissionFault::BadConfig;
    return PartStatus::Fault;
}

inline float mapHeadingRef(const MissionManager &ms)
{
    switch (ms.part) {
        case Part::BEntry:
        case Part::BExplore:
        case Part::BProve:
            return cellExplorerHeadingRef(ms.exploreB);
        case Part::AExplore:
        case Part::AProve:
        case Part::AExit:
        case Part::Line:
            break;
    }
    return cellExplorerHeadingRef(ms.explore);
}

// A stalled pivot is a corner against a wall: cut the motors and let the explorer creep clear
// and turn again. Stall: not such a pivot; StuckTurn: retries used; None: will retry.
template <uint8_t N>
inline MissionFault turnStall(CellExplorerT<N> &ce, const CellExplorerParams &p,
                              const MotionFeedback &fb)
{
    if (ce.phase != ExplorePhase::Turn || ce.freeing) {
        return MissionFault::Stall;
    }
    return cellExplorerTurnJammed(ce, p, fb) ? MissionFault::None : MissionFault::StuckTurn;
}

inline MissionFault explorerTurnStall(MissionManager &ms, const MissionParams &p,
                                      const MotionFeedback &fb)
{
    switch (ms.part) {
        case Part::AExplore:
        case Part::AProve:
        case Part::AExit:
            return turnStall(ms.explore, p, fb);
        case Part::BExplore:
        case Part::BProve:
            return turnStall(ms.exploreB, p, fb);
        case Part::Line:
        case Part::BEntry:
            break;
    }
    return MissionFault::Stall;
}

inline DriveCommand tick(MissionManager &ms, const MissionParams &p, const Perception &pc)
{
    const MotionFeedback &fb = pc.motion;
    MotionTarget target;
    target.distRefMm = fb.distMm; // default: stand still
    // Parts with a map square to its directions; the others hold the heading they have.
    target.headingRefDeg = ms.stage == RunStage::WaitStart || !partUsesMap(ms.part)
                               ? fb.headingDeg
                               : mapHeadingRef(ms);
    target.newMove = true;

    DriveCommand cmd;
    switch (ms.stage) {
        case RunStage::WaitStart: {
            if (ms.start.started) {
                Part first = Part::AExplore;
                Part last = Part::AExplore;
                if (!resolveRange(p, first, last)) {
                    missionFail(ms, MissionFault::BadConfig);
                    return DriveCommand{};
                }
                ms.lastPart = last;
                partBegin(ms, first, p, fb);
                ms.stage = RunStage::Running;
            }
            return cmd; // motors off until the run starts
        }

        case RunStage::Running: {
            cmd.enable = true;
            PartStatus st = runPart(ms, p, pc, target);
            for (uint8_t hops = 0;
                 hops < PART_COUNT && (st == PartStatus::Done || st == PartStatus::HandOver);
                 ++hops) {
                Part next = Part::AExplore;
                if (!partAfter(ms.part, ms.lastPart, next)) {
                    ms.stage = RunStage::Done; // the last part of the run has ended
                    break;
                }
                const bool movingOn = st == PartStatus::HandOver;
                partBegin(ms, next, p, fb);
                if (!movingOn) {
                    break;
                }
                st = runPart(ms, p, pc, target); // the next part acts in this tick
            }
            if (st == PartStatus::Fault) {
                missionFail(ms, ms.fault);
                return DriveCommand{};
            }
            break;
        }

        case RunStage::Done:
            // Brake at zero duty: a robot turned by hand for the next trial is not driven back.
            cmd.enable = true;
            return cmd;

        case RunStage::Fault:
            return cmd;
    }

    // The line and the way from its end onto the entry tile keep their own controller.
    const bool onLine = ms.part == Part::Line || (ms.part == Part::BEntry && ms.entering);
    const MotionOutput out =
        motionControlStep(ms.control, onLine ? p.lineControl : p.control, target, fb, p.dtMs);
    if (ms.control.stalled) {
        const MissionFault f = target.pivot ? explorerTurnStall(ms, p, fb) : MissionFault::Stall;
        if (f == MissionFault::None) {
            motionControlReset(ms.control);
            return DriveCommand{};
        }
        missionFail(ms, f);
        return DriveCommand{};
    }
    cmd.left = out.left;
    cmd.right = out.right;
    return cmd;
}

} // namespace mission_detail

// For a caller that sets `ms.start.started` itself.
inline DriveCommand missionStep(MissionManager &ms, const MissionParams &p, const Perception &pc)
{
    const DriveCommand cmd = mission_detail::tick(ms, p, pc);
    if (ms.stage != RunStage::Fault) {
        ms.phase = mission_detail::phaseOf(ms);
    }
    return cmd;
}

// One tick of a run; `go` is the operator's start.
inline DriveCommand missionTick(MissionManager &ms, const MissionParams &p, const Perception &pc,
                                bool go)
{
    runStartTick(ms.start, go);
    return missionStep(ms, p, pc);
}
