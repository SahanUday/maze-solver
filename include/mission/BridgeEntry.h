// ============================================================================
//  mission/BridgeEntry.h  --  from the line's end onto Section B's entry tile: drive straight on
//  along the line's last heading and stop on the tile's centre. No hardware, no Arduino.h -
//  testable under env:native.
//
//  The line follower hands over where the board ends onto the entry tile's black floor
//  (LineStatus::OnFloor). The tile's centre lies a known distance past the board's end; marker B,
//  a white frame around a black box on that centre, is read on the way and, when it is told,
//  puts the stop on its box's middle instead. Section B's map begins where the robot stops
//  (SectionB.h). docs/architecture/decisions/0037-end-the-line-on-section-b-floor.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "core/MathUtil.h"
#include "motion/MotionPrimitives.h"
#include "motion/MotionTypes.h"
#include "sense/FloorPattern.h"
#include "sense/Perception.h"
#include "spec/measurements/Robot.h"

struct BridgeEntryParams {
    float speedMmS = 0.0f;
    float boardToCentreMm = 0.0f; // the board's end to the entry tile's centre
    // Marker B's centre is taken for the stop only this close to where the board's end puts it.
    float markerTrustMm = 0.0f;
    PatternParams marker; // marker B's windows
};

enum class EntryStatus : uint8_t {
    Running,
    Done,  // stopped on the tile's centre
    Stuck, // the drive made no progress
};

struct BridgeEntry {
    Straight drive;
    FloorPattern floor;
    float estimateMm = 0.0f; // the tile's centre on the axle's odometer, from the board's end
    bool markerSeen = false;
    bool markerUsed = false;     // the stop was moved onto the marker's centre
    float markerCentreMm = 0.0f; // the box's middle on the odometer
};

// Begin from the hand-over. `floorFromMm`: the axle's odometer when the array met the floor (the
// array was then over the board's end); `headingDeg`: the line's last heading.
inline void bridgeEntryBegin(BridgeEntry &be, const BridgeEntryParams &p, const MotionFeedback &fb,
                             float floorFromMm, float headingDeg)
{
    be = BridgeEntry{};
    be.estimateMm = floorFromMm + IR_ARRAY_FORWARD_OFFSET_MM + p.boardToCentreMm;
    const float distMm = be.estimateMm - fb.distMm;
    straightBegin(be.drive, fb, distMm > 0.0f ? distMm : 0.0f, p.speedMmS, 0.0f, headingDeg);
}

// One tick. The pattern is read along the array's path (arrayPosMm), as Section A's marker is
// (MarkerExit.h): the box's middle under the array is where the axle stops.
inline EntryStatus bridgeEntryStep(BridgeEntry &be, const BridgeEntryParams &p,
                                   const PlanParams &plan, const Perception &pc, uint16_t dtMs,
                                   MotionTarget &target)
{
    const MotionFeedback &fb = pc.motion;
    float centre = 0.0f;
    if (!be.markerSeen && floorPatternStep(be.floor, pc.floor, arrayPosMm(fb), p.marker, centre) ==
                              PatternEvent::Marker) {
        be.markerSeen = true;
        be.markerCentreMm = centre;
        if (absf(centre - be.estimateMm) <= p.markerTrustMm) {
            be.markerUsed = true;
            straightRetarget(be.drive, centre, 0.0f, plan.accelMmS2);
        }
    }
    switch (straightStep(be.drive, plan, fb, 0.0f, dtMs, target)) {
        case MoveStatus::Done:
            return EntryStatus::Done;
        case MoveStatus::Stuck:
            return EntryStatus::Stuck;
        case MoveStatus::Running:
            break;
    }
    return EntryStatus::Running;
}
