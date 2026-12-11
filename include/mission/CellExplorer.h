// ============================================================================
//  CellExplorer.h  --  explore a maze cell by cell: stand and read the walls, turn to the next tile
//  the planner picks, drive it. No hardware, no Arduino.h - testable under env:native.
//
//    Sense -> Turn -> Sense -> Step -> ... (Step rolls on through a centre when the tile ahead is
//    the next one; BackOut reverses where the way on is straight back; on a frozen map
//    Step -> Arc -> Step takes a corner without stopping)
//
//  Sense stands still and reads the cell's three walls; the planner (lib/maze) picks the next
//  tile; Turn faces it; Step drives it, reading the walls of the tile ahead on the way. Where the
//  way on from a tile the robot has driven into is straight back (a dead end, mostly), BackOut
//  reverses instead of turning round, a tile at a time, planning again after each. The explorer is
//  generic in the maze size (ExplorerT<N>) and knows nothing of what ends the search. Its caller
//  can ask it to stop on the tile it is heading for (cellExplorerStopHere) and says, each tick,
//  whether a stop that was not yet asked for is due (ExploreInput); it tells the caller when it has
//  explored everything reachable, or has stopped where asked. cellExplorerDriveTo() sends it to a
//  chosen tile over checked edges, and cellExplorerDriveKept() does so on a map kept from an
//  earlier run, by the quickest route. docs/architecture/modules/cell_explorer.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "Maze.h"
#include "Proof.h"
#include "core/MathUtil.h"
#include "mission/Fault.h"
#include "mission/StepCell.h"
#include "motion/Heading.h"
#include "motion/MotionPrimitives.h"
#include "motion/MotionTypes.h"
#include "sense/Perception.h"
#include "spec/fixed/Hardware.h"
#include "spec/fixed/Rules.h"
#include "spec/tuning/CellExplorer.h"

constexpr float STOP_STILL_MM_S = 5.0f; // below this the robot has stopped
constexpr uint16_t STOP_STILL_MS = 150; // ... for this long

enum class ExplorePhase : uint8_t { Sense, Turn, Step, BackOut, Arc };

enum class ExploreStatus : uint8_t {
    Running,
    Explored, // nothing reachable is left unvisited (wallsOnly)
    Stopped,  // standing on the tile a stop was asked for, the map in step with the odometer
    Braked,   // the stop braked at once and the wheels have stopped
    Fault,    // `fault` says why
    AtTarget, // standing on the tile cellExplorerDriveTo() was given
};

struct CellExplorerParams {
    StepCellParams step;
    uint16_t senseMs = SECTION_A_SENSE_MS;
    uint8_t frontTries = SECTION_A_FRONT_TRIES;
    uint8_t rescans = SECTION_A_RESCANS;
    uint8_t resumes = SECTION_A_RESUMES;
    uint8_t turnRetries = SECTION_A_TURN_RETRIES;
    float turnFreeMm = SECTION_A_TURN_FREE_MM; // creep before a retried turn; 0 = none
    uint8_t maxBlocked = SECTION_A_MAX_BLOCKED;
    float stuckAcceptMm = SECTION_A_STUCK_ACCEPT_MM;
    // Where the way on is straight back from a tile driven into, reverse it (BackOut) instead of
    // turning round.
    bool backOut = SECTION_A_BACK_OUT;
    uint8_t backMaxTiles = SECTION_A_BACK_OUT_MAX_TILES; // tiles reversed in a row, at most
    // The run reads walls only: the search ends (Explored) when every reachable tile has been
    // entered, instead of being rescanned and failed.
    bool wallsOnly = false;
    // The explorer never plans or routes through the start tile: re-entering it before the finish
    // aborts the attempt (rules p.5). What lies only behind it is then not explored, and a tile
    // only reachable through it has no route. Off, it avoids the tile when another way exists.
    bool keepOutOfStart = false;
    uint16_t dtMs = CONTROL_LOOP_PERIOD_MS;
};

// What the caller knows each tick.
struct ExploreInput {
    // A requested stop brakes at once, wherever the step was going, instead of running on to the
    // centre.
    bool brakeOnStop = false;
    // A stop is due but only once the step has ended (the pattern that asks for it was seen too
    // late to ask during the step): taken if the step ends this tick and no stop was asked for.
    bool lateStopOffer = false;
    // A stop may be due a little farther on (a marker half crossed): a step that ends short of
    // `creepToMm` on the odometer carries on to it, once, for the stop to be asked on the way.
    bool creepOffer = false;
    float creepToMm = 0.0f;
};

template <uint8_t N> struct CellExplorerT {
    ExplorePhase phase = ExplorePhase::Sense;
    MissionFault fault = MissionFault::None;

    maze::ExplorerT<N> map;
    // cellExplorerDriveTo(): head for `target`, not the nearest unvisited tile.
    bool targetMode = false;
    typename maze::ExplorerT<N>::Index target = 0;
    // cellExplorerDriveKept(): the way is the quickest one (`route`, planned at each stop) and not
    // the one of fewest tiles.
    bool quickest = false;
    maze::TimedRoute route;
    // The first reading of the drive is compared with the map before anything is recorded: the map
    // was kept from an earlier run, and the robot must stand where it has it (MapMismatch).
    bool checkFirst = false;
    // The kept map is trusted and left as it is. The walls read on the way are not written (a fast
    // drive reads them badly, and a wall wrongly heard would close the route it is driving).
    bool mapFrozen = false;
    // The corner before the target is taken as an arc too (it needs arcs on): the robot ends on the
    // target a little off its middle. Off, that corner is taken from rest, so that the side walls
    // can centre the robot before it stops.
    bool arcIntoTarget = false;
    // Arriving on the target facing `rollOutDir`, roll on over its centre at `rollOutMmS` instead
    // of stopping (0 = stop). `rollingOut`: this move does.
    float rollOutMmS = 0.0f;
    maze::Dir rollOutDir = maze::Dir::North;
    bool rollingOut = false;
    // Times a reading turned a checked edge of the cell the robot stood in the other way. On a kept
    // map that is a correction: the safe run saves the corrected map for the fast run (RunSave.h).
    uint16_t edits = 0;
    float h0 = 0.0f; // the gyro heading at the start; map North is this

    StepCell step;
    Turn turn;
    // An arc corner (frozen map only). The step ends at its entry (`arcPending`), turning `arcTurn`
    // (+1 left, -1 right) to face `arcTo`; `arcChain` counts arcs with no full tile between.
    Arc arc;
    bool arcPending = false;
    int8_t arcTurn = 0;
    maze::Dir arcTo = maze::Dir::North;
    uint8_t arcChain = 0;

    // The cell being read: votes while standing, and what they said.
    uint8_t votes[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
    uint16_t senseMs = 0;
    bool frontHeard = false;
    bool frontEverHeard = false; // the front sensor has heard a wall in this run: it works
    // Edges of the cell the robot is in (bit = maze::Dir) that a sensor heard open on the way in.
    // Standing, a silent front is ambiguous (a wall inside the dead zone is silent too); an edge
    // that a side sensor measured on the approach is not.
    uint8_t openHeard = 0;
    // Edges of this cell a side sensor was turned to look at (peeked), and those it found open.
    // A side sensor has no dead zone: it settles a silent front, and costs a quarter turn.
    uint8_t peekTried = 0;
    uint8_t peekedOpen = 0;
    bool peeking = false;
    maze::Dir peekEdge = maze::Dir::North;
    bool sideEverHeard = false; // a side sensor has heard a wall in this run: they work

    maze::Dir turnTo = maze::Dir::North;
    uint8_t turnTries = 0;
    Straight turnFree; // the creep that frees a jammed turn
    bool freeing = false;
    uint8_t frontTries = 0;
    uint8_t rescans = 0;
    uint8_t resumes = 0;

    // The step in progress: whether the explorer has been moved into its target cell, how many
    // cells it was moved, and whether the planner has chosen what happens at that centre.
    bool entered = false;
    uint8_t advanced = 0;
    bool decided = false;
    bool resumeNext = false;
    // Standing on a centre of the last step's way, not turned since: the edge behind is open.
    // `advanced` is then the tiles of that step still behind, `reversed` those backed out of.
    bool steppedIn = false;
    uint8_t reversed = 0;
    bool afterStop = false; // standing after a step cut short: decide what stopped it

    // The caller asked for a stop on this tile: no wall or planner decides this centre any more.
    bool stopHere = false;
    bool lateTaken = false; // the stop was taken from the offer: the caller is to be told
    bool crept = false;     // this step has carried on for a stop due farther on (creepOffer)
    bool braking = false;
    uint16_t stillMs = 0; // standing still since braking, or at the end of a move

    float headingFixDeg = 0.0f;
    uint16_t moves = 0;
    uint16_t turns = 0;
    uint16_t blocked = 0; // steps that ended short of their centre
};

// The Section A map.
using CellExplorer = CellExplorerT<SECTION_A_SIZE_TILES>;
// The Section B map: 9x9 tiles in a start-relative 17x17 frame (ADR 0014, 0019).
using CellExplorerB = CellExplorerT<SECTION_B_SIZE_TILES>;

template <uint8_t N> inline void cellExplorerReset(CellExplorerT<N> &ce)
{
    ce = CellExplorerT<N>{};
    maze::explorerInit(ce.map);
}

namespace cell_explorer_detail
{

// The gyro heading when the robot is square to map direction `d`. Map directions run clockwise,
// the gyro counter-clockwise.
inline float gridHeading(float h0, maze::Dir d)
{
    return headingWrapDeg(h0 - 90.0f * static_cast<float>(static_cast<uint8_t>(d)));
}

// The sweep that ends exactly on `targetDeg` going the way the quarter turns say (right is
// negative). Turning from where the robot is, not from a nominal 90, keeps the last turn's error
// out of this one.
inline float sweepTo(float fromDeg, float targetDeg, uint8_t quarters)
{
    float d = headingWrapDeg(targetDeg - fromDeg);
    if (quarters == 1 && d >= 0.0f) {
        d -= 360.0f;
    } else if (quarters != 1 && d <= 0.0f) {
        d += 360.0f; // left, or a half turn counter-clockwise
    }
    return d;
}

template <uint8_t N> inline void clearVotes(CellExplorerT<N> &ce)
{
    for (auto &row : ce.votes) {
        for (auto &v : row) {
            v = 0;
        }
    }
    ce.senseMs = 0;
}

template <uint8_t N>
inline void observe(CellExplorerT<N> &ce, bool front, bool frontHeard, bool left, bool leftHeard,
                    bool right, bool rightHeard)
{
    if (!ce.mapFrozen) {
        const uint8_t before = ce.map.cell[ce.map.pos];
        maze::explorerObserve(ce.map, front && frontHeard, left && leftHeard, right && rightHeard);
        maze::explorerObserveOpen(ce.map, !front && frontHeard, !left && leftHeard,
                                  !right && rightHeard);
        // A checked edge that now reads the other way (the checked bits are the high nibble).
        if (((before ^ ce.map.cell[ce.map.pos]) & (before >> 4) & 0x0F) != 0) {
            ++ce.edits;
        }
    }
    ce.frontHeard = frontHeard;
}

// What the standing votes of one edge say: whether the sensor answered, and a wall or not.
inline maze::EdgeHeard edgeHeard(const uint8_t (&votes)[3])
{
    bool unreliable = false;
    maze::EdgeHeard e;
    e.heard = step_detail::heard(votes);
    e.wall = step_detail::verdict(votes, unreliable);
    return e;
}

// One tick of standing votes on the three edges.
inline void voteStanding(uint8_t (&front)[3], uint8_t (&left)[3], uint8_t (&right)[3],
                         const WallView &w)
{
    step_detail::vote(front, w.frontValid, w.front);
    step_detail::vote(left, w.leftValid, w.left);
    step_detail::vote(right, w.rightValid, w.right);
}

// Record what the standing votes say.
template <uint8_t N> inline void observeVotes(CellExplorerT<N> &ce)
{
    const maze::EdgeHeard f = edgeHeard(ce.votes[0]);
    const maze::EdgeHeard l = edgeHeard(ce.votes[1]);
    const maze::EdgeHeard r = edgeHeard(ce.votes[2]);
    ce.frontEverHeard = ce.frontEverHeard || f.heard;
    if (ce.peeking) {
        // The edge was turned to the right-hand sensor (the robot turned left): a wall it heard, or
        // an answer from far, or silence from a sensor that is known to work, all say what is
        // there.
        ce.peeking = false;
        if (!(r.heard && r.wall) && (r.heard || ce.sideEverHeard)) {
            ce.peekedOpen =
                static_cast<uint8_t>(ce.peekedOpen | (1u << static_cast<uint8_t>(ce.peekEdge)));
        }
    }
    ce.sideEverHeard = ce.sideEverHeard || l.heard || r.heard;
    observe(ce, f.wall, f.heard, l.wall, l.heard, r.wall, r.heard);
}

// The standing votes against the map (maze::explorerAgrees).
template <uint8_t N> inline maze::Agreement agreementWithMap(const CellExplorerT<N> &ce)
{
    return maze::explorerAgrees(ce.map, edgeHeard(ce.votes[0]), edgeHeard(ce.votes[1]),
                                edgeHeard(ce.votes[2]));
}

template <uint8_t N> inline void observeWalls(CellExplorerT<N> &ce, const CellWalls &w)
{
    observe(ce, w.front, w.frontHeard, w.left, w.leftHeard, w.right, w.rightHeard);
}

// The explorer is `advanced` cells into the step; make that the number the odometer says.
template <uint8_t N>
inline void reconcile(CellExplorerT<N> &ce, const StepCellParams &sp, const MotionFeedback &fb)
{
    int cells = stepCellCells(ce.step, sp, fb);
    cells = cells < 0 ? 0 : cells;
    while (ce.advanced < cells && maze::explorerAdvance(ce.map)) {
        ++ce.advanced;
        ++ce.moves;
    }
    while (ce.advanced > cells && ce.advanced > 0) {
        maze::explorerRetreat(ce.map);
        --ce.advanced;
    }
}

template <uint8_t N> inline void beginSense(CellExplorerT<N> &ce)
{
    clearVotes(ce);
    ce.phase = ExplorePhase::Sense;
}

// Start a turn to face map direction `to` from where the robot is, without forgetting the tries.
template <uint8_t N>
inline void startTurn(CellExplorerT<N> &ce, const MotionFeedback &fb, maze::Dir to)
{
    ce.freeing = false;
    const uint8_t quarters = static_cast<uint8_t>(
        (static_cast<uint8_t>(to) + 4 - static_cast<uint8_t>(ce.map.heading)) & 3);
    const float target = gridHeading(ce.h0, to);
    ce.steppedIn = false;
    ce.turnTo = to;
    turnBegin(ce.turn, fb, target, sweepTo(fb.headingDeg, target, quarters));
    ce.phase = ExplorePhase::Turn;
}

// Reverse a tile of the step that drove in (StepCell.h).
template <uint8_t N>
inline void beginBackOut(CellExplorerT<N> &ce, const CellExplorerParams &p,
                         const MotionFeedback &fb)
{
    stepCellBeginBack(ce.step, p.step, fb, gridHeading(ce.h0, ce.map.heading), ce.advanced);
    ce.phase = ExplorePhase::BackOut;
}

// The next move of the quickest way from the map's cell to `goal`, searched again when `replan`.
template <uint8_t N>
inline bool quickestStep(CellExplorerT<N> &ce, const CellExplorerParams &p,
                         typename maze::ExplorerT<N>::Index goal, bool replan, maze::Dir &next)
{
    if (replan &&
        !maze::explorerPlanRoute(ce.map, goal, maze::kRouteCost, p.keepOutOfStart, ce.route)) {
        return false;
    }
    return maze::explorerRouteNext(ce.map, ce.route, next);
}

// The next step of a drive to the target. The quickest route is planned while the robot stands and
// only followed while it rolls: false then also where it has to be planned again.
template <uint8_t N>
inline bool driveStep(CellExplorerT<N> &ce, const CellExplorerParams &p, bool standing,
                      maze::Dir &next)
{
    if (!ce.quickest) {
        return maze::explorerRoute(ce.map, ce.map.pos, ce.target, next, p.keepOutOfStart);
    }
    return quickestStep(ce, p, ce.target, standing, next);
}

// Arcs need a route known ahead: the drive on a frozen map.
template <uint8_t N> inline bool arcsOn(const CellExplorerT<N> &ce, const CellExplorerParams &p)
{
    return p.step.arc.on && ce.quickest && ce.mapFrozen && !ce.stopHere;
}

// Whether the route turns at the tile ahead: +1 left, -1 right, 0 no arc. The turn into the target
// is taken from rest unless `arcIntoTarget` says the target needs no centring.
template <uint8_t N> inline int8_t cornerAfter(const CellExplorerT<N> &ce, maze::Dir heading)
{
    typename maze::ExplorerT<N>::Index ahead = 0;
    typename maze::ExplorerT<N>::Index into = 0;
    maze::Dir next = heading;
    if (!maze::ExplorerT<N>::neighbour(ce.map.pos, heading, ahead) || ahead == ce.target ||
        !maze::explorerRouteStepFrom(ce.map, ce.route, ahead, next) ||
        (!ce.arcIntoTarget && maze::ExplorerT<N>::neighbour(ahead, next, into) &&
         into == ce.target)) {
        return 0;
    }
    if (next == maze::turnLeft(heading)) {
        return 1;
    }
    return next == maze::turnRight(heading) ? -1 : 0;
}

// Whether the front wall may place the entry: not where the corner tile is known open ahead, the
// wall seen being beyond it.
template <uint8_t N> inline bool cornerWallAhead(const CellExplorerT<N> &ce)
{
    typename maze::ExplorerT<N>::Index ahead = 0;
    if (!maze::ExplorerT<N>::neighbour(ce.map.pos, ce.map.heading, ahead)) {
        return true;
    }
    const uint8_t c = ce.map.cell[ahead];
    return (c & maze::wallBit(ce.map.heading)) != 0 || (c & maze::checkedBit(ce.map.heading)) == 0;
}

// Begin the arc at `entryMm` on the odometer, from the move in's running reference.
template <uint8_t N>
inline void beginArc(CellExplorerT<N> &ce, const CellExplorerParams &p, float entryMm, float refMm,
                     float refSpeedMmS)
{
    const bool left = ce.arcTurn > 0;
    arcBegin(ce.arc, entryMm, refMm, refSpeedMmS, stepCellArcSpeed(ce.step, p.step),
             stepCellArcRadius(ce.step, p.step), gridHeading(ce.h0, ce.map.heading),
             left ? 90.0f : -90.0f, p.step.arc.rampFrac, p.step.arc.leadMs);
    ce.arcTo = left ? maze::turnLeft(ce.map.heading) : maze::turnRight(ce.map.heading);
    ce.arcPending = false;
    ce.phase = ExplorePhase::Arc;
}

// What every move to the tile ahead starts with.
template <uint8_t N> inline void resetMove(CellExplorerT<N> &ce)
{
    ce.entered = false;
    ce.advanced = 0;
    ce.decided = false;
    ce.resumeNext = false;
    ce.crept = false;
}

// The arc is round: move the map into the corner tile and start the leg out, or the next arc.
// False: the map has no edge to cross.
template <uint8_t N>
inline bool finishArc(CellExplorerT<N> &ce, const CellExplorerParams &p, const MotionFeedback &fb)
{
    if (!maze::explorerAdvance(ce.map)) {
        ce.fault = MissionFault::NoRoute;
        return false;
    }
    maze::explorerFace(ce.map, ce.arcTo);
    ++ce.moves;
    if (ce.arcChain < 255) {
        ++ce.arcChain;
    }
    ce.step.afterArc = true; // an arc from here on is the next of a chain
    ce.steppedIn = false;
    ce.reversed = 0;
    resetMove(ce);
    const float radius = stepCellArcRadius(ce.step, p.step);
    ce.arcTurn = ce.arcChain < p.step.arc.chainMax ? cornerAfter(ce, ce.map.heading) : 0;
    const bool toArc = ce.arcTurn != 0;
    // Corner after corner with no straight between: the next arc begins where this one ended. With
    // a late start the leg between them is that start (two left corners in a row came out on the
    // inside, both level 4 runs of 2026-12-09).
    if (toArc &&
        stepCellPitch(ce.step, p.step) - radius - stepCellArcEntryShortMm(ce.step, p.step) < 1.0f) {
        beginArc(ce, p, ce.arc.targetMm, ce.arc.refMm, ce.arc.refSpeedMmS);
        return true;
    }
    stepCellBeginAfterArc(ce.step, p.step, fb, ce.arc.targetMm, ce.arc.refMm, ce.arc.refSpeedMmS,
                          gridHeading(ce.h0, ce.map.heading), radius, toArc);
    ce.step.arcWallAhead = !toArc || cornerWallAhead(ce);
    ce.step.openAhead = true;
    ce.arcPending = toArc;
    ce.phase = ExplorePhase::Step;
    return true;
}

// Choose what happens at this centre with the walls known: face and drive, read again, back out,
// or end. Called when the robot stands still on a centre. True: the search is over (`wallsOnly`
// and every reachable tile entered, or standing on the target).
template <uint8_t N>
inline bool planNext(CellExplorerT<N> &ce, const CellExplorerParams &p, const MotionFeedback &fb)
{
    using namespace maze;
    for (;;) {
        Dir next = Dir::North;
        if (ce.targetMode) {
            if (ce.map.pos == ce.target) {
                return true; // at the target
            }
            if (!driveStep(ce, p, true, next)) {
                ce.fault = MissionFault::TargetUnreachable;
                return false;
            }
        } else if (!explorerPlan(ce.map, next, p.keepOutOfStart)) {
            if (p.wallsOnly) {
                return true; // every reachable tile has been entered
            }
            if (ce.rescans >= p.rescans) {
                ce.fault = MissionFault::NoRoute;
                return false;
            }
            ++ce.rescans; // a wall that was only a bad reading can strand the search
            explorerRescan(ce.map);
            beginSense(ce);
            return false;
        }
        if (ce.steppedIn && p.backOut && ce.reversed < p.backMaxTiles &&
            next == opposite(ce.map.heading)) {
            beginBackOut(ce, p, fb);
            return false;
        }
        if (next != ce.map.heading) {
            ce.turnTries = 0;
            startTurn(ce, fb, next);
            return false;
        }
        const uint8_t headBit = static_cast<uint8_t>(1u << static_cast<uint8_t>(ce.map.heading));
        const bool openOnApproach = ((ce.openHeard | ce.peekedOpen) & headBit) != 0;
        // The route runs over checked edges: the way ahead is known to be open.
        if (!ce.targetMode && !ce.frontHeard && !openOnApproach &&
            !maze::explorerAheadVisited(ce.map)) {
            if (ce.sideEverHeard && (ce.peekTried & headBit) == 0) {
                // Silent: a wall inside the front sensor's dead zone, or nothing for metres (the
                // maze's exit). Turn a quarter left so the right-hand sensor, which has no dead
                // zone, looks at this edge.
                ce.peekTried = static_cast<uint8_t>(ce.peekTried | headBit);
                ce.peekEdge = ce.map.heading;
                ce.peeking = true;
                ce.turnTries = 0;
                startTurn(ce, fb, turnLeft(ce.map.heading));
                return false;
            }
            // A front that is not heard may be a wall in the sensor's dead zone: look again, and
            // after enough tries take it as one.
            if (++ce.frontTries < p.frontTries) {
                beginSense(ce);
                return false;
            }
            ce.frontTries = 0;
            maze::explorerObserve(ce.map, true, false, false);
            ce.frontHeard = true;
            continue;
        }
        ce.frontTries = 0;
        ce.arcChain = 0; // standing still: no arcs behind
        ce.step.afterArc = false;
        ce.arcTurn = arcsOn(ce, p) ? cornerAfter(ce, ce.map.heading) : 0;
        ce.arcPending = ce.arcTurn != 0;
        if (ce.arcPending) {
            stepCellBeginToArc(ce.step, p.step, fb, gridHeading(ce.h0, ce.map.heading));
            ce.step.arcWallAhead = cornerWallAhead(ce);
        } else {
            stepCellBegin(ce.step, p.step, fb, gridHeading(ce.h0, ce.map.heading));
        }
        ce.step.openAhead = ce.targetMode || openOnApproach || maze::explorerAheadVisited(ce.map);
        resetMove(ce);
        ce.phase = ExplorePhase::Step;
        return false;
    }
}

// The step's walls are in (the explorer is in the cell ahead): record them and decide whether to
// roll on, or stop on this centre. False: the map says a wall is there (NoRoute).
template <uint8_t N> inline bool onWallsReady(CellExplorerT<N> &ce, const CellExplorerParams &p)
{
    if (!ce.entered) {
        if (!maze::explorerAdvance(ce.map)) {
            ce.fault = MissionFault::NoRoute; // the map says a wall is there
            return false;
        }
        ce.entered = true;
        ++ce.advanced;
        ++ce.moves;
    }
    CellWalls w = ce.step.walls;
    ce.frontEverHeard = ce.frontEverHeard || w.frontHeard;
    if (!w.frontHeard && ce.frontEverHeard) {
        // The window opens a wall's distance ahead of its tile (167-197 mm from the axle, past the
        // sensor's dead zone) and nothing answered: the tile is open to beyond the sensor's range,
        // as at the maze's exit. Standing at a centre this is ambiguous (a wall inside the dead
        // zone is silent too), which is why Sense takes an unheard front for a wall.
        w.front = false;
        w.frontHeard = true;
    }
    observeWalls(ce, w);
    ce.sideEverHeard = ce.sideEverHeard || w.leftHeard || w.rightHeard;
    ce.peekTried = 0;
    ce.peekedOpen = 0;
    {
        const uint8_t h = static_cast<uint8_t>(ce.map.heading);
        ce.openHeard = 0;
        ce.openHeard =
            static_cast<uint8_t>(ce.openHeard | ((w.frontHeard && !w.front ? 1u : 0u) << h));
        ce.openHeard = static_cast<uint8_t>(
            ce.openHeard | ((w.rightHeard && !w.right ? 1u : 0u) << ((h + 1) & 3)));
        ce.openHeard = static_cast<uint8_t>(ce.openHeard |
                                            ((w.leftHeard && !w.left ? 1u : 0u) << ((h + 3) & 3)));
    }
    maze::Dir next = ce.map.heading;
    const bool straightOn =
        !ce.stopHere &&
        (ce.targetMode ? driveStep(ce, p, false, next)
                       : maze::explorerPlan(ce.map, next, p.keepOutOfStart) && ce.frontHeard);
    if (straightOn && next == ce.map.heading) {
        ce.arcChain = 0; // a full tile straight on
        ce.step.afterArc = false;
        ce.arcTurn = arcsOn(ce, p) ? cornerAfter(ce, ce.map.heading) : 0;
        if (ce.arcTurn != 0 &&
            stepCellCanBrakeToArc(ce.step, p.step,
                                  ce.step.straight.targetMm - ce.step.straight.refMm +
                                      stepCellPitch(ce.step, p.step) -
                                      stepCellArcEntryShortMm(ce.step, p.step))) {
            stepCellContinueToArc(ce.step, p.step); // the next tile is straight on, then an arc
            ce.step.arcWallAhead = cornerWallAhead(ce);
            ce.arcPending = true;
        } else {
            ce.arcTurn = 0;
            stepCellContinue(ce.step, p.step); // the next tile is straight on: no stop
        }
        ce.step.openAhead =
            ce.step.openAhead || ce.targetMode || (w.frontHeard && !w.front && !ce.stopHere);
        ce.entered = false;
        return true;
    }
    if (ce.targetMode && ce.rollOutMmS > 0.0f && ce.map.pos == ce.target &&
        ce.map.heading == ce.rollOutDir && !ce.stopHere) {
        // On the target and facing the way on: pass its centre rolling.
        ce.step.straight.vEndMmS =
            ce.rollOutMmS < ce.step.straight.vMaxMmS ? ce.rollOutMmS : ce.step.straight.vMaxMmS;
        ce.rollingOut = true;
    }
    ce.decided = true; // the step stops on this centre by itself
    return true;
}

inline bool standingStill(const MotionFeedback &fb)
{
    return fb.speedMmS < STOP_STILL_MM_S && fb.speedMmS > -STOP_STILL_MM_S;
}

// A stopping move whose profile has run out, the wheels at rest for STOP_STILL_MS, no more than
// `stuckAcceptMm` short: it has arrived. Friction does not let the loops close the rest, and past
// the point they back too gently to move. The next move starts from where it stands.
template <uint8_t N>
inline bool settled(CellExplorerT<N> &ce, const CellExplorerParams &p, const MotionFeedback &fb)
{
    const Straight &s = ce.step.straight;
    const bool still = s.vEndMmS == 0.0f && s.refSpeedMmS == 0.0f && standingStill(fb);
    ce.stillMs = still ? static_cast<uint16_t>(ce.stillMs + p.dtMs) : 0;
    const float shortMm = s.forward ? s.targetMm - fb.distMm : fb.distMm - s.targetMm;
    return ce.stillMs >= STOP_STILL_MS && shortMm <= p.stuckAcceptMm;
}

// The status for a finished search.
template <uint8_t N> inline ExploreStatus searchOver(const CellExplorerT<N> &ce)
{
    return ce.targetMode ? ExploreStatus::AtTarget : ExploreStatus::Explored;
}

} // namespace cell_explorer_detail

// Start exploring from where the robot stands: map North is its heading now.
template <uint8_t N> inline void cellExplorerStart(CellExplorerT<N> &ce, const MotionFeedback &fb)
{
    ce.h0 = fb.headingDeg;
    cell_explorer_detail::beginSense(ce);
}

// Head for map tile `target` over checked edges instead of exploring, by the fewest tiles. Call it
// standing on a centre, after Explored or AtTarget, or after Stopped once cellExplorerClearStop()
// has cleared the stop. Ends with AtTarget, or the fault TargetUnreachable when no checked path
// exists. Lasts until the next reset. `checkHere`: the map was kept from an earlier run; the walls
// read standing here must agree with it (maze::explorerAgrees) or the drive ends in MapMismatch.
template <uint8_t N>
inline void cellExplorerDriveTo(CellExplorerT<N> &ce, typename maze::ExplorerT<N>::Index target,
                                bool checkHere = false)
{
    ce.targetMode = true;
    ce.target = target;
    ce.checkFirst = checkHere;
    ce.quickest = false;
    ce.mapFrozen = false;
    ce.arcIntoTarget = false;
    ce.rollOutMmS = 0.0f;
    ce.rollingOut = false;
    cell_explorer_detail::beginSense(ce);
}

// The same on a map kept from an earlier run, by the quickest route (maze::explorerPlanRoute).
// `freezeMap`: the walls read on the way are not written to the map, and the robot does not stand
// to read them. `arcIntoTarget`: see CellExplorerT.
template <uint8_t N>
inline void cellExplorerDriveKept(CellExplorerT<N> &ce, typename maze::ExplorerT<N>::Index target,
                                  bool freezeMap, bool checkHere, bool arcIntoTarget = false)
{
    cellExplorerDriveTo(ce, target, checkHere);
    ce.quickest = true;
    ce.mapFrozen = freezeMap;
    ce.arcIntoTarget = arcIntoTarget;
}

// A drive to the target that, arriving facing `dir`, passes its centre at `speedMmS` instead of
// stopping (the fast run off Section A's marker tile). After cellExplorerDriveKept.
template <uint8_t N>
inline void cellExplorerRollOut(CellExplorerT<N> &ce, maze::Dir dir, float speedMmS)
{
    ce.rollOutDir = dir;
    ce.rollOutMmS = speedMmS;
}

// Stop on the tile the step is heading for. No wall or planner decides this centre any more.
template <uint8_t N> inline void cellExplorerStopHere(CellExplorerT<N> &ce)
{
    ce.stopHere = true;
    ce.decided = true;
}

// Take back a stop asked for with cellExplorerStopHere(), so the explorer can go on from the tile
// it stopped on (to drive to a chosen tile, say).
template <uint8_t N> inline void cellExplorerClearStop(CellExplorerT<N> &ce)
{
    ce.stopHere = false;
    ce.decided = false;
    ce.lateTaken = false;
    ce.braking = false;
    ce.stillMs = 0;
}

// The edge `d` of the cell the robot is in is not a known wall.
template <uint8_t N> inline bool cellExplorerEdgeOpen(const CellExplorerT<N> &ce, maze::Dir d)
{
    return (ce.map.cell[ce.map.pos] & maze::wallBit(d)) == 0;
}

// The edge `d` of the cell the robot is in is not a known wall and leads off the map or to a tile
// the robot has not been in: a way it has not been through.
template <uint8_t N> inline bool cellExplorerEdgeToNew(const CellExplorerT<N> &ce, maze::Dir d)
{
    typename maze::ExplorerT<N>::Index other = 0;
    return cellExplorerEdgeOpen(ce, d) && (!maze::ExplorerT<N>::neighbour(ce.map.pos, d, other) ||
                                           !maze::explorerVisited(ce.map, other));
}

// The gyro heading when the robot is square to the map's current heading.
template <uint8_t N> inline float cellExplorerHeadingRef(const CellExplorerT<N> &ce)
{
    return cell_explorer_detail::gridHeading(ce.h0, ce.map.heading);
}

// Turn to face map direction `to`, the number of tries starting afresh. Run it with
// cellExplorerTurnStep(), or let cellExplorerStep() run it when the explorer asked for it.
template <uint8_t N>
inline void cellExplorerBeginTurn(CellExplorerT<N> &ce, const MotionFeedback &fb, maze::Dir to)
{
    ce.turnTries = 0;
    cell_explorer_detail::startTurn(ce, fb, to);
}

enum class TurnStatus : uint8_t { Running, Done, Fault };

// The turn in progress is jammed: it made no progress, or the motors stalled pushing. Creep clear
// and turn again (cellExplorerTurnStep() runs the creep), up to `turnRetries` times; false, with
// the fault StuckTurn, once they are used. Forward for a rear corner, each try adding to the last;
// on the last, back past where the turn began, for a front one.
template <uint8_t N>
inline bool cellExplorerTurnJammed(CellExplorerT<N> &ce, const CellExplorerParams &p,
                                   const MotionFeedback &fb)
{
    if (++ce.turnTries > p.turnRetries) {
        ce.fault = MissionFault::StuckTurn;
        return false;
    }
    if (p.turnFreeMm > 0.0f) {
        const bool last = ce.turnTries >= p.turnRetries;
        const float dist = last ? -2.0f * p.turnFreeMm : p.turnFreeMm;
        straightBegin(ce.turnFree, fb, dist, 0.5f * p.step.cruiseMmS, 0.0f, fb.headingDeg);
        ce.freeing = true;
    } else {
        cell_explorer_detail::startTurn(ce, fb, ce.turnTo);
    }
    return true;
}

// One tick of the turn in progress. Done: the map faces the new way. A turn that makes no progress
// is started again `turnRetries` times, then Fault (StuckTurn).
template <uint8_t N>
inline TurnStatus cellExplorerTurnStep(CellExplorerT<N> &ce, const CellExplorerParams &p,
                                       const MotionFeedback &fb, MotionTarget &target)
{
    if (ce.freeing) {
        // Creeping clear of the wall the turn jammed on, then the turn again.
        target.pivot = false;
        if (straightStep(ce.turnFree, p.step.plan, fb, 0.0f, p.dtMs, target) !=
            MoveStatus::Running) {
            cell_explorer_detail::startTurn(ce, fb, ce.turnTo);
        }
        return TurnStatus::Running;
    }
    target.pivot = true;
    const MoveStatus st = turnStep(ce.turn, p.step.plan, fb, p.dtMs, target);
    if (st == MoveStatus::Done) {
        maze::explorerFace(ce.map, ce.turnTo);
        ++ce.turns;
        return TurnStatus::Done;
    }
    if (st == MoveStatus::Stuck) {
        if (!cellExplorerTurnJammed(ce, p, fb)) {
            return TurnStatus::Fault;
        }
        if (ce.freeing) {
            target.pivot = false;
            straightStep(ce.turnFree, p.step.plan, fb, 0.0f, p.dtMs, target);
        }
    }
    return TurnStatus::Running;
}

// One tick. Fills `target` for the motion controller (the caller owns it and applies it).
template <uint8_t N>
inline ExploreStatus cellExplorerStep(CellExplorerT<N> &ce, const CellExplorerParams &p,
                                      const ExploreInput &in, const Perception &pc,
                                      MotionTarget &target)
{
    using namespace cell_explorer_detail;
    const MotionFeedback &fb = pc.motion;

    switch (ce.phase) {
        case ExplorePhase::Turn: {
            const TurnStatus ts = cellExplorerTurnStep(ce, p, fb, target);
            if (ts == TurnStatus::Done) {
                beginSense(ce); // the new front may be an edge nothing has looked at
            }
            break;
        }

        case ExplorePhase::Sense: {
            voteStanding(ce.votes[0], ce.votes[1], ce.votes[2], pc.walls);
            ce.senseMs = static_cast<uint16_t>(ce.senseMs + p.dtMs);
            // A frozen map records nothing and the route over it is checked, so the votes decide
            // nothing: only a stop that no wall explains, or the start check, needs the robot to
            // stand and look.
            const uint16_t standMs =
                ce.mapFrozen && !ce.afterStop && !ce.checkFirst ? 0 : p.senseMs;
            if (ce.senseMs >= standMs && ce.afterStop) {
                ce.afterStop = false;
                bool unreliable = false;
                const bool wallAhead = step_detail::verdict(ce.votes[0], unreliable) ||
                                       !step_detail::heard(ce.votes[0]);
                if (!wallAhead && ce.resumes < p.resumes) {
                    // No wall explains the stop: carry on to the planned centre.
                    ++ce.resumes;
                    ce.resumeNext = true;
                    ce.decided = false;
                    ce.phase = ExplorePhase::Step;
                } else {
                    ce.resumes = 0;
                    reconcile(ce, p.step, fb); // the cell it stopped on, by the odometer
                    observeVotes(ce);
                    if (planNext(ce, p, fb)) {
                        return searchOver(ce);
                    }
                }
            } else if (ce.senseMs >= standMs) {
                if (ce.checkFirst) {
                    ce.checkFirst = false;
                    // Nothing compared does not agree: a check that compared nothing has not shown
                    // the robot is where the map has it.
                    if (agreementWithMap(ce) != maze::Agreement::Agrees) {
                        ce.fault = MissionFault::MapMismatch;
                        return ExploreStatus::Fault;
                    }
                }
                observeVotes(ce);
                if (planNext(ce, p, fb)) {
                    return searchOver(ce);
                }
            }
            // A drive that does not stand to look moves in the tick it decides: rolling into
            // Section B, a tick with no target would stop the wheels.
            if (standMs != 0 || ce.phase != ExplorePhase::Step) {
                break;
            }
        }
            [[fallthrough]];

        case ExplorePhase::Step: {
            if (ce.resumeNext) {
                stepCellResume(ce.step, p.step, fb, cellExplorerHeadingRef(ce));
                ce.resumeNext = false;
            }
            MoveStatus st = stepCellStep(ce.step, p.step, fb, pc.walls, p.dtMs, target);
            ce.headingFixDeg += stepCellTakeHeadingFix(ce.step);
            if (ce.stopHere && in.brakeOnStop && !ce.braking) {
                // On the tile to stop on: stop as soon as the wheels can, wherever the step was
                // going (rolling on through the centre, or stopping on it).
                reconcile(ce, p.step, fb); // the tile the odometer says it is on
                ce.braking = true;
                straightRetarget(ce.step.straight, fb.distMm, 0.0f, planDecel(p.step.plan));
            }
            if (ce.braking) {
                // Where it stops does not matter, only that it has: a wheel that sticks a little
                // short of the braking point is not a stuck step.
                const bool still = ce.step.straight.refSpeedMmS == 0.0f && standingStill(fb);
                ce.stillMs = still ? static_cast<uint16_t>(ce.stillMs + p.dtMs) : 0;
                if (ce.stillMs >= STOP_STILL_MS) {
                    ce.steppedIn =
                        ce.decided && !ce.step.blocked; // facing on from the tile it came in by
                    ce.reversed = 0;
                    return ExploreStatus::Braked;
                }
            }
            // Not before an arc: the corner tile is entered when the arc is done.
            if (ce.step.wallsReady && !ce.decided && !ce.step.blocked && !ce.stopHere &&
                !ce.arcPending) {
                if (!onWallsReady(ce, p)) {
                    return ExploreStatus::Fault;
                }
            }
            if (!ce.braking && settled(ce, p, fb)) {
                st = MoveStatus::Done; // the walls put the centre right again
            }
            if (st == MoveStatus::Stuck && !ce.braking) {
                ce.fault = MissionFault::StuckStep;
                return ExploreStatus::Fault;
            }
            if (st == MoveStatus::Done && ce.rollingOut) {
                ce.rollingOut = false; // over the target's centre, still rolling
                return searchOver(ce);
            }
            // The robot runs ahead of its profile (15-25 mm, 2026-12-08): start the arc where the
            // robot reaches the entry, or it swings wide.
            if (st == MoveStatus::Running && ce.arcPending &&
                fb.distMm >= ce.step.straight.targetMm) {
                st = MoveStatus::Done;
            }
            if (st == MoveStatus::Done && ce.arcPending) {
                // At the entry and rolling. A move cut short by a wall falls through to the stop.
                ce.arcPending = false;
                if (!ce.step.blocked && !ce.stopHere && ce.step.straight.vEndMmS > 0.0f) {
                    beginArc(ce, p, ce.step.straight.targetMm, ce.step.straight.refMm,
                             ce.step.straight.refSpeedMmS);
                    break;
                }
            }
            if (st == MoveStatus::Done && !ce.stopHere && !ce.crept && in.creepOffer &&
                in.creepToMm > fb.distMm) {
                // Ended short of the marker's far frame (a marker off the tile's centre): go on
                // until it is told, which brakes; the front's stop still holds against a wall.
                ce.crept = true;
                straightExtend(ce.step.straight, in.creepToMm - ce.step.straight.targetMm, 0.0f);
                st = MoveStatus::Running;
            }
            if (st == MoveStatus::Done && !ce.stopHere && in.lateStopOffer) {
                // Stopped a little short of the centre, with the far frame not yet long enough to
                // be reported: it is still the stop.
                cellExplorerStopHere(ce);
                ce.lateTaken = true;
            }
            if (st == MoveStatus::Done) {
                ce.steppedIn = ce.decided && !ce.step.blocked;
                ce.reversed = 0;
                if (ce.stopHere) {
                    if (!in.brakeOnStop) {
                        reconcile(ce, p.step, fb);
                    }
                    return ExploreStatus::Stopped;
                }
                if (ce.step.blocked) {
                    ++ce.blocked;
                    if (ce.blocked > p.maxBlocked) {
                        ce.fault = MissionFault::TooManyStops;
                        return ExploreStatus::Fault;
                    }
                    ce.afterStop = true; // stand and look: a wall, or something that has gone
                    beginSense(ce);
                } else if (!ce.decided) {
                    reconcile(ce, p.step, fb); // stopped without a verdict
                    beginSense(ce);
                } else {
                    ce.resumes = 0;
                    if (planNext(ce, p, fb)) {
                        return searchOver(ce);
                    }
                }
            }
            break;
        }

        case ExplorePhase::Arc: {
            const MoveStatus st = arcStep(ce.arc, p.step.plan, fb, p.dtMs, target);
            if (st == MoveStatus::Stuck) {
                ce.fault = MissionFault::StuckStep;
                return ExploreStatus::Fault;
            }
            if (st == MoveStatus::Done && !finishArc(ce, p, fb)) {
                return ExploreStatus::Fault;
            }
            break;
        }

        case ExplorePhase::BackOut: {
            const MoveStatus st = stepCellBackStep(ce.step, p.step, fb, pc.walls, p.dtMs, target);
            const bool arrived = st == MoveStatus::Done || settled(ce, p, fb);
            if (st == MoveStatus::Stuck && !arrived) {
                ce.fault = MissionFault::StuckStep;
                return ExploreStatus::Fault;
            }
            if (arrived) {
                maze::explorerRetreat(ce.map); // a tile back, facing the same way
                ++ce.reversed;
                if (ce.advanced > 0) {
                    --ce.advanced;
                }
                ce.steppedIn = ce.advanced > 0; // more of the way it drove is behind
                ce.openHeard = 0;               // heard on the way into the tile it has left
                if (planNext(ce, p, fb)) {
                    return searchOver(ce);
                }
            }
            break;
        }
    }
    return ce.fault != MissionFault::None ? ExploreStatus::Fault : ExploreStatus::Running;
}
