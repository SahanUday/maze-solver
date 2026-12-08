// ============================================================================
//  MarkerExit.h  --  from the approach marker out of the maze: tell the marker, find the way out
//  of its tile, drive on over the strip and the gap, and hand over to the line follower. No
//  hardware, no Arduino.h - testable under env:native.
//
//  The marker (white frame, black box, white frame under the array) is a floor pattern read while
//  the robot steps. The robot stops on its tile and stands there reading the three edges it faces
//  (Stand): the way out is the one that answers from beyond the maze or not at all. The map marks
//  it a wall, so that exploring on never drives out through it, and keeps its direction. Later,
//  with the maze explored and the robot back on the tile, it turns to that edge (Turn) and drives
//  on (Approach) until the first line view past the gap. docs/architecture/modules/marker_exit.md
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

// After the gap, the robot hands over to the line follower. Not at the first sweep that is not air:
// the dark patch just past the gap reads black, and the gap's trailing edge can show a false line.
// It waits until the array has been off the gap for `minMm`, and then takes the first real line
// view.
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

// Stand: reading the edges on the marker's tile (AExplore). AExit: Return to the tile if the proof
// ended elsewhere, Turn to the way out, Approach over the strip and the gap.
enum class ExitPhase : uint8_t { Stand, Turn, Approach, Return };

enum class ApproachStatus : uint8_t { Running, HandOver, NoLine };

// What standing on the marker's tile made of the three edges it faces.
enum class ExitChoice : uint8_t { Wait, Front, Left, Right, NoWay };

struct MarkerExitParams {
    PatternParams pattern;
    // After the marker: drive on at approachSpeedMmS through the gap, hand over to the follower at
    // the first line past it, give up if there is none within noLineMm of the marker's centre.
    float approachSpeedMmS = LINE_APPROACH_SPEED_MM_S;
    float noLineMm = APPROACH_NO_LINE_MM;
    float handoverMinMm = BRIDGE_HANDOVER_MIN_MM;
    // The gap may not read as air on this robot (it read 915-1010 on the real course, below the
    // black floor's 1009-1020): a line view this far past the marker's box centre is the line.
    float handoverNoGapMm = BRIDGE_HANDOVER_NO_GAP_MM;
};

struct MarkerExit {
    ExitPhase phase = ExitPhase::Stand;
    FloorPattern floor;
    bool atMarker = false;       // the marker has been seen
    float markerCentreMm = 0.0f; // the black box's middle, on the odometer of the array's line
    bool sideExit = false;       // the way out is to a side of the heading it is left from
    // Standing on the marker's tile to find the way out: the readings of the front, left and right
    // sensors, a silent one counted as the sensor's range, sampled every other tick.
    bool standing = false;
    uint16_t standMs = 0;
    uint16_t exitMm[3][16] = {{0}, {0}, {0}};
    uint8_t exitN = 0;
    // The way out of the marker's tile, once found (markerExitStandStep): a map direction.
    bool exitKnown = false;
    maze::Dir exitDir = maze::Dir::North;
    Straight approach;
    BridgeHandover bridge;
    bool gapSeen = false;
    // The map tile the marker is on, once Section A's exploring has ended there (markerTileKeep).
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

// Feed one step tick to the pattern. True on the tick the marker is told (the far frame has been
// crossed, which puts the robot's axle about at the tile's centre). Only while stepping: the
// pattern is a length along the path, and a pivot at a centre sweeps the array across the frame
// with the odometer standing still (or creeping by a wheel's slip).
inline bool markerWatch(MarkerExit &me, const Perception &pc, const PatternParams &pp)
{
    float centre = 0.0f;
    if (floorPatternStep(me.floor, pc.floor, arrayPosMm(pc.motion), pp, centre) ==
        PatternEvent::Marker) {
        me.markerCentreMm = centre;
        me.atMarker = true;
        return true;
    }
    return false;
}

// The marker is under the array as far as the path goes, for a robot that stopped a little short of
// the tile's centre (FloorPattern.h). `centreMm` is the box's middle; the caller makes it the
// marker's with markerTaken().
inline bool markerPending(const MarkerExit &me, const MotionFeedback &fb, const PatternParams &pp,
                          float &centreMm)
{
    return floorPatternMarkerPending(me.floor, pp, arrayPosMm(fb), centreMm);
}

// The marker is being crossed and not yet told (floorPatternMarkerUnderWay): `axleMm` is how far
// the axle must go, on its odometer, for it to be told at the latest.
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

// Section A's exploring has ended on the marker: `tile` is the map tile the robot is on.
inline void markerTileKeep(MarkerExit &me, maze::ExplorerT<SECTION_A_SIZE_TILES>::Index tile)
{
    me.tile = tile;
    me.tileKnown = true;
}

// Drive on from here, straight along `headingDeg`, over the strip and the gap. The pattern starts
// afresh: what the array has seen so far belongs to the marker. The robot stands on the tile's
// centre, which is the box's middle: the marker's centre on the odometer is where the axle is.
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

// Stand on the marker's tile and read the three edges.
inline void markerExitBeginStand(MarkerExit &me)
{
    me.phase = ExitPhase::Stand;
    me.standing = true;
    me.standMs = 0;
    me.exitN = 0;
}

// One tick standing. After `senseMs`, the way out is told from the three edges: a tile's far wall
// is within 2.5 m, the room beyond the exit is not (unmeasured on the robot). Each sensor's reading
// is the median of the samples (a dropout is counted as silence, a silence as the sensor's range),
// and an edge counts only if the map holds no wall there and no tile the robot has been in beyond
// it (`front`, `left`, `right`: the caller's say). The edge that reads farthest is the way out, and
// it must not read as a wall. A silent front may be a wall inside the sensor's dead zone; a silent
// side cannot, so a side that is as far wins over it. Two edges as far as each other, or no edge
// that is not a wall, are `NoWay`: the robot does not guess the way out of the maze.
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

// The way out is told: kept as a map direction, and the stand is over.
inline void markerExitFound(MarkerExit &me, maze::Dir dir)
{
    me.exitKnown = true;
    me.exitDir = dir;
    me.standing = false;
}

// One tick of the drive over the gap. HandOver: the line is in view past it, and the follower takes
// over, mid-stride. NoLine: none within `noLineMm` of the marker's centre.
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
