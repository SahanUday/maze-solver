// ============================================================================
// mission/BridgeEntry.h  --  from the line's end onto Section B's entry tile: drive on and stop
// on marker B. No hardware, no Arduino.h.
//
// Marker B is told by the same floor pattern as marker A, watched from the line on, so no
// distance from the board's end is assumed. Without it the side walls give the stop, and also
// steer toward the middle. Section B's map begins where the robot stops (SectionB.h).
// docs/architecture/modules/bridge_entry.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "motion/MotionPrimitives.h"
#include "motion/MotionTypes.h"
#include "sense/FloorPattern.h"
#include "sense/Perception.h"
#include "sense/WallSense.h"
#include "spec/measurements/Robot.h"

struct BridgeEntryParams {
    float speedMmS = 0.0f;     // to stop on the entry tile
    float rollSpeedMmS = 0.0f; // rolling through it (BridgeEntry::rollThrough)
    // Marker B must be told before this much floor has passed under the array from the board's end.
    float markerWithinMm = 0.0f;
    float frontStopMm = 0.0f; // with no marker told, no nearer to a wall ahead than this reading
    float wallKp = 0.0f;      // deg toward the middle per mm off it; 0 = hold the line's heading
    float steerMaxDeg = 0.0f; // ... at most this
    // Without the marker: stop this far past where both side walls were first heard. 0 = off.
    float wallsToCentreMm = 0.0f;
    // The side sensors report late: the robot is this long past where the odometer says it was.
    float wallsLagS = 0.0f;
    float wallsArmMm = 0.0f; // walls are looked for only this far into the line
};

enum class EntryStatus : uint8_t {
    Running,
    Done,     // stopped on the tile's centre, by marker B or by the side walls
    RolledIn, // over the tile's middle, moving on (BridgeEntry::rollThrough)
    NoMarker, // the floor ran on past where the marker can be, and it was not told
    Stuck,    // the drive made no progress
};

struct BridgeEntry {
    Straight drive;
    FloorPattern floor;
    bool whiteSeen = false;      // the array has met white since the line's end
    bool markerSeen = false;     // the marker was told: the stop is on its centre
    float markerCentreMm = 0.0f; // the box's middle on the odometer of the array's line
    bool watching = false;
    float watchFromMm = 0.0f;
    bool wallsHeard = false;
    bool wallsSure = false; // both side walls have lasted: this is the entry tile
    float wallsFromMm = 0.0f;
    float wallsSpeedMmS = 0.0f; // when both were first heard
    float wallsLastMm = 0.0f;
    // Roll on through the entry tile and hand over moving (fast run going straight on).
    bool rollThrough = false;
};

// One tick of the watch for marker B. Section B's floor may read as air and is taken for black.
// The line part runs it too, so a frame crossed before the hand-over is not lost.
inline bool bridgeEntryWatch(BridgeEntry &be, const PatternParams &marker, const Perception &pc)
{
    float centre = 0.0f;
    if (!be.markerSeen && floorPatternStep(be.floor, airAsBlack(pc.floor), arrayPosMm(pc.motion),
                                           marker, centre) == PatternEvent::Marker) {
        be.markerSeen = true;
        be.markerCentreMm = centre;
    }
    return be.markerSeen;
}

constexpr float ENTRY_WALLS_SURE_MM = 60.0f; // both walls over this far are no stray echo
constexpr float ENTRY_WALLS_GAP_MM = 40.0f;  // a shorter loss of one is bridged

// One tick of the watch for the entry tile's side walls, from `wallsArmMm` into the line (the
// walls at its start are Section A's). True once both have lasted.
inline bool bridgeEntryWalls(BridgeEntry &be, const BridgeEntryParams &p, const Perception &pc)
{
    const float distMm = pc.motion.distMm;
    if (!be.watching) {
        be.watching = true;
        be.watchFromMm = distMm;
    }
    if (be.wallsSure || p.wallsToCentreMm <= 0.0f || distMm - be.watchFromMm < p.wallsArmMm) {
        return be.wallsSure;
    }
    if (pc.walls.left && pc.walls.right) {
        if (!be.wallsHeard) {
            be.wallsHeard = true;
            be.wallsFromMm = distMm;
            be.wallsSpeedMmS = pc.motion.speedMmS;
        }
        be.wallsLastMm = distMm;
        be.wallsSure = distMm - be.wallsFromMm >= ENTRY_WALLS_SURE_MM;
    } else if (be.wallsHeard && distMm - be.wallsLastMm > ENTRY_WALLS_GAP_MM) {
        be.wallsHeard = false;
    }
    return be.wallsSure;
}

constexpr float ENTRY_SQUARE_MAX_DEG = 35.0f; // farther off an axis than this is not squared

// The maze direction nearest the line's last heading (the two sections stand square to each
// other). `mazeDeg`: Section A's map North.
inline float bridgeEntrySquare(float lineDeg, float mazeDeg)
{
    const float off = headingWrapDeg(lineDeg - mazeDeg);
    const int quarter = static_cast<int>(off / 90.0f + (off >= 0.0f ? 0.5f : -0.5f));
    const float axis = headingWrapDeg(mazeDeg + 90.0f * static_cast<float>(quarter));
    const float turn = headingWrapDeg(axis - lineDeg);
    return turn > ENTRY_SQUARE_MAX_DEG || turn < -ENTRY_SQUARE_MAX_DEG ? lineDeg : axis;
}

inline float bridgeEntryWallStopMm(const BridgeEntry &be, const BridgeEntryParams &p)
{
    return be.wallsFromMm + p.wallsToCentreMm - p.wallsLagS * be.wallsSpeedMmS;
}

// Begin from the hand-over; the watch carries on. `floorFromMm`: the axle's odometer when the
// array met the floor. The drive gives up `markerWithinMm` past it.
inline void bridgeEntryBegin(BridgeEntry &be, const BridgeEntryParams &p, const MotionFeedback &fb,
                             float floorFromMm, float headingDeg)
{
    const float distMm = floorFromMm + p.markerWithinMm - fb.distMm;
    straightBegin(be.drive, fb, distMm > 0.0f ? distMm : 0.0f,
                  be.rollThrough ? p.rollSpeedMmS : p.speedMmS, 0.0f, headingDeg);
}

// Heading offset toward the middle (deg, CCW positive), only once on the white where the tile's
// walls are. Two walls that disagree with the corridor's width give none.
inline float bridgeEntryTrim(BridgeEntry &be, const BridgeEntryParams &p, const WallParams &wall,
                             const Perception &pc)
{
    be.whiteSeen = be.whiteSeen || pc.floor == FloorClass::White;
    float errMm = 0.0f;
    if (!(be.whiteSeen || be.wallsSure) || !wallCenterError(pc.walls, wall, errMm)) {
        return 0.0f;
    }
    const float trim = p.wallKp * errMm;
    return trim > p.steerMaxDeg ? p.steerMaxDeg : (trim < -p.steerMaxDeg ? -p.steerMaxDeg : trim);
}

// One tick. The stop is moved onto the marker once told, or without it onto the side walls' middle;
// rolling through, the drive is not braked for either. A wall ahead may only bring the end of the
// drive nearer.
inline EntryStatus bridgeEntryStep(BridgeEntry &be, const BridgeEntryParams &p,
                                   const PatternParams &marker, const WallParams &wall,
                                   const PlanParams &plan, const Perception &pc, uint16_t dtMs,
                                   MotionTarget &target)
{
    const MotionFeedback &fb = pc.motion;
    const bool walls = bridgeEntryWalls(be, p, pc);
    const bool marked = bridgeEntryWatch(be, marker, pc);
    if (marked && be.rollThrough) {
        if (fb.distMm >= be.markerCentreMm) {
            return EntryStatus::RolledIn;
        }
    } else if (marked) {
        straightRetarget(be.drive, be.markerCentreMm, 0.0f, planDecel(plan));
    } else if (walls && be.rollThrough) {
        // No stop, so no allowance for one: hand over a whole wallsToCentreMm past the walls.
        if (fb.distMm >= be.wallsFromMm + p.wallsToCentreMm) {
            return EntryStatus::RolledIn;
        }
    } else if (walls && bridgeEntryWallStopMm(be, p) < be.drive.targetMm) {
        straightRetarget(be.drive, bridgeEntryWallStopMm(be, p), 0.0f, planDecel(plan));
    }
    if (!marked && pc.walls.front) {
        const float wallStopMm = fb.distMm + static_cast<float>(pc.walls.frontMm) - p.frontStopMm;
        if (wallStopMm < be.drive.targetMm) {
            straightRetarget(be.drive, wallStopMm, 0.0f, planDecel(plan));
        }
    }
    const float trimDeg = bridgeEntryTrim(be, p, wall, pc);
    switch (straightStep(be.drive, plan, fb, trimDeg, dtMs, target)) {
        case MoveStatus::Done:
            return be.markerSeen || be.wallsSure ? EntryStatus::Done : EntryStatus::NoMarker;
        case MoveStatus::Stuck:
            return EntryStatus::Stuck;
        case MoveStatus::Running:
            break;
    }
    return EntryStatus::Running;
}
