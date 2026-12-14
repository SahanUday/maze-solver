// ============================================================================
// MarkerExit.h  --  tell the approach marker, find the way out of its tile, drive over the strip
// and the gap and hand over to the line follower. No hardware, no Arduino.h.
//
// On the marker's tile the robot reads its three edges (Stand): the way out answers from beyond
// the maze or not at all. Later it turns to that edge (Turn) and drives on (Approach).
// docs/architecture/modules/marker_exit.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "Maze.h"
#include "motion/MotionPrimitives.h"
#include "motion/MotionTypes.h"
#include "sense/FloorPattern.h"
#include "sense/LineView.h"
#include "sense/Perception.h"
#include "sense/WallSense.h"
#include "spec/fixed/Hardware.h"
#include "spec/fixed/Rules.h"
#include "spec/measurements/Robot.h"
#include "spec/tuning/LineFollow.h"
#include "spec/tuning/MarkerExit.h"

// Hand over at the first line view once the array has been off the gap for `minMm`: the dark
// patch just past the gap reads black and its edge can show a false line.
struct BridgeHandover {
    float offGapSinceMm = -1.0f; // array position where the floor stopped being air; -1 = on it
};

inline void bridgeHandoverReset(BridgeHandover &b)
{
    b.offGapSinceMm = -1.0f;
}

inline bool bridgeHandoverStep(BridgeHandover &b, bool gapSeen, FloorClass floor, const LineView &v,
                               float posMm, float minMm)
{
    if (!gapSeen) {
        return false;
    }
    if (floor == FloorClass::Air) {
        b.offGapSinceMm = -1.0f;
        return false;
    }
    if (b.offGapSinceMm < 0.0f) {
        b.offGapSinceMm = posMm;
    }
    return posMm - b.offGapSinceMm >= minMm && v.onLine;
}

enum class ExitPhase : uint8_t { Stand, Turn, Approach, Return };

enum class ApproachStatus : uint8_t { Running, HandOver, NoLine };

enum class ExitChoice : uint8_t { Wait, Front, Left, Right, NoWay };

struct MarkerExitParams {
    PatternParams pattern;
    float approachSpeedMmS = MARKER_TO_LINE_SPEED_MM_S;
    float noLineMm = APPROACH_NO_LINE_MM;
    float handoverMinMm = BRIDGE_HANDOVER_MIN_MM;
    // The gap may not read as air: a line view this far past the marker's centre is the line.
    float handoverNoGapMm = BRIDGE_HANDOVER_NO_GAP_MM;
};

struct MarkerExit {
    ExitPhase phase = ExitPhase::Stand;
    FloorPattern floor;
    bool atMarker = false;       // the marker has been seen
    float markerCentreMm = 0.0f; // the black box's middle, on the odometer of the array's line
    bool sideExit = false;       // the way out is to a side of the heading it is left from
    // Standing to find the way out: front, left and right readings, silent ones as the range.
    bool standing = false;
    uint16_t standMs = 0;
    uint16_t exitMm[3][16] = {{0}, {0}, {0}};
    uint8_t exitN = 0;
    bool exitKnown = false;
    maze::Dir exitDir = maze::Dir::North;
    Straight approach;
    BridgeHandover bridge;
    bool gapSeen = false;
    // The marker's tile, once Section A's exploring has ended there.
    bool tileKnown = false;
    maze::ExplorerT<SECTION_A_SIZE_TILES>::Index tile = 0;
};

namespace marker_exit_detail
{

// Median of the first n of v (sorted in place).
inline uint16_t medianOf(uint16_t *v, uint8_t n)
{
    for (uint8_t i = 1; i < n; ++i) {
        const uint16_t x = v[i];
        uint8_t j = i;
        while (j > 0 && v[j - 1] > x) {
            v[j] = v[j - 1];
            --j;
        }
        v[j] = x;
    }
    return n == 0 ? 0 : v[n / 2];
}

} // namespace marker_exit_detail

// Feed one step tick to the pattern; true when the marker is told. Only while stepping: a pivot
// sweeps the array across the frame without the odometer moving.
inline bool markerWatch(MarkerExit &me, const Perception &pc, const PatternParams &pp)
{
    float centre = 0.0f;
    if (floorPatternStep(me.floor, airAsBlack(pc.floor), arrayPosMm(pc.motion), pp, centre) ==
        PatternEvent::Marker) {
        me.markerCentreMm = centre;
        me.atMarker = true;
        return true;
    }
    return false;
}

// A robot that stopped a little short may have the marker under the array: `centreMm` is the
// box's middle; call markerTaken().
inline bool markerPending(const MarkerExit &me, const MotionFeedback &fb, const PatternParams &pp,
                          float &centreMm)
{
    return floorPatternMarkerPending(me.floor, pp, arrayPosMm(fb), centreMm);
}

// The marker is being crossed: it is told at the latest when the axle reaches `axleMm`.
inline bool markerUnderWay(const MarkerExit &me, const PatternParams &pp, float &axleMm)
{
    float tellByMm = 0.0f;
    if (!floorPatternMarkerUnderWay(me.floor, pp, tellByMm)) {
        return false;
    }
    axleMm = tellByMm - IR_ARRAY_FORWARD_OFFSET_MM;
    return true;
}

inline void markerTaken(MarkerExit &me, float centreMm)
{
    me.markerCentreMm = centreMm;
    me.atMarker = true;
}

inline void markerTileKeep(MarkerExit &me, maze::ExplorerT<SECTION_A_SIZE_TILES>::Index tile)
{
    me.tile = tile;
    me.tileKnown = true;
}

// Drive on along `headingDeg`. The pattern starts afresh, and the marker's centre on the odometer
// is where the axle is now.
inline void markerExitBeginApproach(MarkerExit &me, const MarkerExitParams &p,
                                    const MotionFeedback &fb, float headingDeg)
{
    me.markerCentreMm = fb.distMm;
    straightBegin(me.approach, fb, 1000.0f, p.approachSpeedMmS, 0.0f, headingDeg);
    bridgeHandoverReset(me.bridge);
    floorPatternReset(me.floor);
    me.gapSeen = false;
    me.phase = ExitPhase::Approach;
}

inline void markerExitBeginStand(MarkerExit &me)
{
    me.phase = ExitPhase::Stand;
    me.standing = true;
    me.standMs = 0;
    me.exitN = 0;
}

// One tick standing. After `senseMs` the way out is the farthest edge that is not a wall, among
// those with no mapped wall and no visited tile beyond (`front`, `left`, `right`). A silent front
// may be a wall in the dead zone, so a silent side as far wins. A tie, or none, is `NoWay`.
inline ExitChoice markerExitStandStep(MarkerExit &me, const Perception &pc, const WallParams &wall,
                                      uint16_t senseMs, uint16_t dtMs, bool front, bool left,
                                      bool right)
{
    me.standMs = static_cast<uint16_t>(me.standMs + dtMs);
    if (me.exitN < 16 && ((me.standMs / dtMs) & 1u) != 0) {
        me.exitMm[0][me.exitN] = pc.walls.frontValid ? pc.walls.frontMm : US_RANGE_CAP_MM;
        me.exitMm[1][me.exitN] = pc.walls.leftValid ? pc.walls.leftMm : US_RANGE_CAP_MM;
        me.exitMm[2][me.exitN] = pc.walls.rightValid ? pc.walls.rightMm : US_RANGE_CAP_MM;
        ++me.exitN;
    }
    if (me.standMs < senseMs) {
        return ExitChoice::Wait;
    }
    const uint16_t mm[3] = {marker_exit_detail::medianOf(me.exitMm[0], me.exitN),
                            marker_exit_detail::medianOf(me.exitMm[1], me.exitN),
                            marker_exit_detail::medianOf(me.exitMm[2], me.exitN)};
    const bool open[3] = {front && mm[0] >= wall.frontMm, left && mm[1] >= wall.sideMm,
                          right && mm[2] >= wall.sideMm};
    // A silent front ranks just below a silent side.
    const uint16_t score[3] = {mm[0] >= US_RANGE_CAP_MM ? static_cast<uint16_t>(mm[0] - 1) : mm[0],
                               mm[1], mm[2]};
    int best = -1;
    bool tied = false;
    for (int i = 0; i < 3; ++i) {
        if (!open[i]) {
            continue;
        }
        if (best < 0 || score[i] > score[best]) {
            best = i;
            tied = false;
        } else if (score[i] == score[best]) {
            tied = true;
        }
    }
    if (best < 0 || tied) {
        return ExitChoice::NoWay;
    }
    return best == 0 ? ExitChoice::Front : (best == 1 ? ExitChoice::Left : ExitChoice::Right);
}

inline void markerExitFound(MarkerExit &me, maze::Dir dir)
{
    me.exitKnown = true;
    me.exitDir = dir;
    me.standing = false;
}

// HandOver: the line is in view past the gap. NoLine: none within `noLineMm`.
inline ApproachStatus markerExitApproachStep(MarkerExit &me, const MarkerExitParams &p,
                                             const PlanParams &plan, const Perception &pc,
                                             uint16_t dtMs, MotionTarget &target)
{
    const MotionFeedback &fb = pc.motion;
    const float pos = arrayPosMm(fb);
    float centre = 0.0f;
    if (floorPatternStep(me.floor, pc.floor, pos, p.pattern, centre) == PatternEvent::Gap) {
        me.gapSeen = true;
    }
    const bool pastTheGap = pos - me.markerCentreMm >= p.handoverNoGapMm && pc.line.onLine &&
                            pc.floor == FloorClass::Mixed;
    if (bridgeHandoverStep(me.bridge, me.gapSeen, pc.floor, pc.line, pos, p.handoverMinMm) ||
        pastTheGap) {
        return ApproachStatus::HandOver;
    }
    if (pos - me.markerCentreMm >= p.noLineMm) {
        return ApproachStatus::NoLine;
    }
    straightStep(me.approach, plan, fb, 0.0f, dtMs, target);
    return ApproachStatus::Running;
}
