// ============================================================================
//  mission/BridgeEntry.h  --  from the line's end onto Section B's entry tile: drive straight on
//  along the line's last heading and stop on marker B. No hardware, no Arduino.h - testable under
//  env:native.
//
//  The line follower hands over where the board ends onto the entry tile's black floor
//  (LineStatus::OnFloor). Marker B, the rules' white frame around a black box on the entry tile's
//  centre, is read on the way with Section A's floor pattern, and the robot stops on its box's
//  middle, as Section A's explorer does on marker A. No distance from the board's end to the
//  centre is assumed: where the board ends on the tile differs from arena to arena. Section B's
//  map begins where the robot stops (SectionB.h).
//  docs/architecture/decisions/0037-end-the-line-on-section-b-floor.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "motion/MotionPrimitives.h"
#include "motion/MotionTypes.h"
#include "sense/FloorPattern.h"
#include "sense/Perception.h"
#include "spec/measurements/Robot.h"

struct BridgeEntryParams {
    float speedMmS = 0.0f;
    // Marker B must be told before this much floor has passed under the array from the board's end.
    float markerWithinMm = 0.0f;
    PatternParams marker; // marker B's windows
};

enum class EntryStatus : uint8_t {
    Running,
    Done,     // stopped on marker B's centre
    NoMarker, // the floor ran on past where the marker can be, and it was not told
    Stuck,    // the drive made no progress
};

struct BridgeEntry {
    Straight drive;
    FloorPattern floor;
    bool markerSeen = false;     // the marker was told: the stop is on its centre
    float markerCentreMm = 0.0f; // the box's middle on the odometer of the array's line
};

// Begin from the hand-over. `floorFromMm`: the axle's odometer when the array met the floor (the
// array was then over the board's end); `headingDeg`: the line's last heading. The drive's end is
// the give-up line: the array `markerWithinMm` past the board's end, the axle as far past
// `floorFromMm`.
inline void bridgeEntryBegin(BridgeEntry &be, const BridgeEntryParams &p, const MotionFeedback &fb,
                             float floorFromMm, float headingDeg)
{
    be = BridgeEntry{};
    const float distMm = floorFromMm + p.markerWithinMm - fb.distMm;
    straightBegin(be.drive, fb, distMm > 0.0f ? distMm : 0.0f, p.speedMmS, 0.0f, headingDeg);
}

// One tick. The pattern is read along the array's path (arrayPosMm), as marker A's is
// (MarkerExit.h). It tells the marker once the far frame is under the array, with the axle about
// 15 mm short of the box's middle; the stop is moved onto that middle (straightRetarget, never
// nearer than braking allows). Section B's floor may read as air: it is taken for black
// (airAsBlack).
inline EntryStatus bridgeEntryStep(BridgeEntry &be, const BridgeEntryParams &p,
                                   const PlanParams &plan, const Perception &pc, uint16_t dtMs,
                                   MotionTarget &target)
{
    const MotionFeedback &fb = pc.motion;
    float centre = 0.0f;
    if (!be.markerSeen && floorPatternStep(be.floor, airAsBlack(pc.floor), arrayPosMm(fb), p.marker,
                                           centre) == PatternEvent::Marker) {
        be.markerSeen = true;
        be.markerCentreMm = centre;
        straightRetarget(be.drive, centre, 0.0f, plan.accelMmS2);
    }
    switch (straightStep(be.drive, plan, fb, 0.0f, dtMs, target)) {
        case MoveStatus::Done:
            return be.markerSeen ? EntryStatus::Done : EntryStatus::NoMarker;
        case MoveStatus::Stuck:
            return EntryStatus::Stuck;
        case MoveStatus::Running:
            break;
    }
    return EntryStatus::Running;
}
