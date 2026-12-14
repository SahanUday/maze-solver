// ============================================================================
// StepCell.h  --  drive from one cell centre to the next, reading its walls on the way.
// No hardware, no Arduino.h.
//
// `sampleLeadMm` before the centre the walls are voted on and `wallsReady` is up: call
// stepCellContinue() to roll on, or nothing to stop on the centre. Side wall ends move the
// centre (sense/WallEdge.h), a wall ahead moves the stop onto the front reading, and the
// corridor's direction corrects the gyro (stepCellTakeHeadingFix()).
//
// docs/architecture/modules/step_cell.md
// ============================================================================

#pragma once

#include <math.h>
#include <stdint.h>

#include "core/MathUtil.h"
#include "motion/MotionPrimitives.h"
#include "spec/fixed/Hardware.h"
#include "spec/measurements/Arena.h"
#include "spec/tuning/Motion.h"
#include "spec/tuning/WallFollow.h"
#include "sense/WallEdge.h"
#include "sense/WallSense.h"
#include "spec/measurements/Robot.h"

struct StepCellParams {
    PlanParams plan;
    WallParams wall;
    float pitchMm = TILE_PITCH_MM;
    float cruiseMmS = SEARCH_SPEED_MM_S;
    float sampleLeadMm = WALL_SAMPLE_LEAD_MM;     // sampling ends this far before the centre
    float sampleWindowMm = WALL_SAMPLE_WINDOW_MM; // ...and starts this much earlier
    float frontStopMm = FRONT_STOP_MM;            // front reading on a centre; 0 = no front logic
    float frontAgreeMm = FRONT_AGREE_MM;          // echoes this close count as agreeing
    float anchorFilter = FRONT_ANCHOR_FILTER;     // weight of each accepted echo
    float echoMs = US_SLOT_MS * US_SENSOR_COUNT; // a sensor's refresh period: a reading is this old
    uint16_t blindMs = FRONT_BLIND_MS; // no front echoes agree this long at the start: blocked
    float snapMm = WALL_SNAP_MM;     // travel along one wall mode to measure the corridor's heading
    float snapGain = WALL_SNAP_GAIN; // share of the measured frame error taken out per stretch
    float snapMinDeg = WALL_SNAP_MIN_DEG;
    float snapMaxDeg = WALL_BIAS_MAX_DEG;       // a bigger one is not the gyro frame
    float backMaxOverMm = BACK_OUT_MAX_OVER_MM; // a reverse is at most this much over the pitch
    // Tile boundaries from the side walls' ends. edgeGateMm = 0 turns them off.
    EdgeParams edge{EDGE_WALL_MAX_MM, EDGE_OPEN_MIN_MM, EDGE_CONFIRM};
    float edgeGateMm = EDGE_GATE_MM;
    float sideForwardMm = US_SIDE_FORWARD_MM; // the side sensors, ahead of the axle
    // How far off the centre line, for the next arc: both walls, this far into the move, the
    // heading this square to it, and no more than the last.
    float sideSettleMm = SIDE_OFFSET_SETTLE_MM;
    float sideSquareDeg = SIDE_OFFSET_SQUARE_DEG;
    float sideMaxMm = SIDE_OFFSET_MAX_MM;
    float edgeBeamTan = 0.0f;                                      // tan(SIDE_EDGE_BEAM_DEG)
    float sideFaceMm[2] = {US_OFFSET_LEFT_MM, US_OFFSET_RIGHT_MM}; // face out from the centreline
    float pitchMinMm = TILE_PITCH_MIN_MM;
    float pitchMaxMm = TILE_PITCH_MAX_MM;
    float pitchGain = PITCH_LEARN_GAIN;
    ArcParams arc;
};
static_assert(SIDE_EDGE_BEAM_DEG == 0.0f, "edgeBeamTan holds tan(SIDE_EDGE_BEAM_DEG): update both");

// A sensor with no echo is reported as a wall (the safe answer) and is not `heard`, so a caller
// can tell "not heard" from "open".
struct CellWalls {
    bool front = false;
    bool left = false;
    bool right = false;
    bool frontHeard = false;
    bool leftHeard = false;
    bool rightHeard = false;
    bool unreliable = false; // some sensor was not heard
};

struct StepCell {
    Straight straight;
    WallSteer steer;
    // Votes per sensor: [0] present, [1] open, [2] no echo.
    uint8_t votes[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
    bool wallsReady = false; // raised once per cell
    CellWalls walls;         // valid while wallsReady
    // Ended short of its cell: a wall inside the stop distance, or no front echo. The map must not
    // advance.
    bool blocked = false;
    // The odometer where the move left a centre, and the centre it is planned to reach.
    float originMm = 0.0f;
    float plannedMm = 0.0f;
    // Latest front echo, as the odometer position where the robot would stop on it, taken where the
    // echo CHANGED.
    uint16_t lastFrontMm = 0;
    float candidateMm = 0.0f;
    bool haveFront = false;   // an echo has come this move
    bool frontAgreed = false; // the latest echo put the wall where the one before did
    // The wall's stop point. It stays true when the sensor goes quiet.
    float wallMm = 0.0f;
    bool haveWall = false;
    float anchorMm = 0.0f; // the stop, smoothed over the agreeing echoes
    bool haveAnchor = false;
    uint16_t blindMs = 0; // time spent waiting at the start for the front sensor
    // The way ahead is known open beyond range (a side sensor measured it): do not wait for a front
    // echo.
    bool openAhead = false;
    uint16_t sameMs = 0; // how long the front reading has stood unchanged
    // Heading correction owed to the caller, and its fit: lateral error against odometer along one
    // wall mode (least squares).
    float snapDeg = 0.0f;
    WallMode trackMode = WallMode::None;
    float lastDistMm = 0.0f;
    float trackStartMm = 0.0f;
    uint16_t trackN = 0;
    float trackS = 0.0f, trackY = 0.0f, trackSS = 0.0f, trackSY = 0.0f, trackH = 0.0f;
    // Tile boundaries: the tile size learned so far (0: use the expected pitch), the cells planned,
    // the side edge trackers and the last boundary taken.
    float pitchEstMm = 0.0f;
    uint8_t cells = 0;
    SideEdge edges[2];
    float lastBoundaryMm = 0.0f;
    bool haveBoundary = false;
    uint16_t boundaries = 0; // since the explorer began
    // The move ends at an arc's entry, `radius` short of the corner tile's centre, still rolling.
    bool arcApproach = false;
    // The corner tile has a wall straight on, so the front sensor may place the entry.
    bool arcWallAhead = true;
    bool afterArc = false; // began where an arc ended: an arc it leads to is the next of a chain
    // Off the centre line, + right: as the walls last had it in this move, and as the last arc
    // since the robot stood left it.
    bool sideSeen = false;
    float sideMm = 0.0f;
    float sideFromMm = 0.0f; // the odometer where the move began
    float exitSideMm = 0.0f;
};

inline float stepCellPitch(const StepCell &sc, const StepCellParams &p)
{
    return sc.pitchEstMm > 0.0f ? sc.pitchEstMm : p.pitchMm;
}

inline void stepCellClearCell(StepCell &sc)
{
    for (auto &row : sc.votes) {
        for (auto &v : row) {
            v = 0;
        }
    }
    sc.wallsReady = false;
    sc.walls = CellWalls{};
    sc.blocked = false;
    sc.haveAnchor = false;
}

namespace step_detail
{

inline void trackReset(StepCell &sc)
{
    sc.trackMode = WallMode::None;
    sc.trackN = 0;
    sc.trackS = sc.trackY = sc.trackSS = sc.trackSY = sc.trackH = 0.0f;
}

inline void begin(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                  float headingRefDeg, float distMm)
{
    straightBegin(sc.straight, fb, distMm, p.cruiseMmS, 0.0f, headingRefDeg);
    stepCellClearCell(sc); // the wall steer keeps its bias: a turn drops it
    sc.plannedMm = sc.straight.targetMm;
    sc.haveFront = false;
    sc.haveWall = false;
    sc.frontAgreed = false;
    sc.blindMs = 0;
    sc.openAhead = false;
    sc.sameMs = 0;
    step_detail::trackReset(sc);
    sc.lastDistMm = fb.distMm;
    sc.cells = 1;
    sideEdgeReset(sc.edges[0]);
    sideEdgeReset(sc.edges[1]);
    sc.haveBoundary = false;
    sc.arcApproach = false;
    sc.arcWallAhead = true;
    sc.sideSeen = false;
    sc.sideFromMm = fb.distMm;
}

} // namespace step_detail

inline void stepCellBegin(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                          float headingRefDeg)
{
    step_detail::begin(sc, p, fb, headingRefDeg, stepCellPitch(sc, p));
    sc.originMm = fb.distMm;
    sc.afterArc = false;
    sc.exitSideMm = 0.0f;
}

inline void stepCellResume(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                           float headingRefDeg)
{
    const float planned = sc.plannedMm;
    const float origin = sc.originMm;
    const uint8_t cells = sc.cells;
    step_detail::begin(sc, p, fb, headingRefDeg, planned - fb.distMm);
    sc.originMm = origin;
    sc.cells = cells;
}

// Roll through this centre and read the cell after it.
inline void stepCellContinue(StepCell &sc, const StepCellParams &p)
{
    const float pitch = stepCellPitch(sc, p);
    straightExtend(sc.straight, pitch, 0.0f);
    sc.plannedMm += pitch;
    if (sc.cells < 255) {
        ++sc.cells;
    }
    stepCellClearCell(sc);
    sc.arcApproach = false;
}

// ---- Corners as arcs -------------------------------------------------------

// At most half the pitch (0 = half).
inline float stepCellArcRadius(const StepCell &sc, const StepCellParams &p)
{
    const float half = 0.5f * stepCellPitch(sc, p);
    return p.arc.radiusMm > 0.0f && p.arc.radiusMm < half ? p.arc.radiusMm : half;
}

// An arc straight after an arc has its own speed.
inline bool stepCellArcChained(const StepCell &sc, const StepCellParams &p)
{
    return sc.afterArc && p.arc.chainSpeedMmS > 0.0f && p.arc.chainSpeedMmS < p.arc.speedMmS;
}

inline float stepCellArcEntryShortMm(const StepCell &sc, const StepCellParams &p)
{
    return stepCellArcRadius(sc, p) -
           (stepCellArcChained(sc, p) ? p.arc.chainEntryLateMm : p.arc.entryLateMm);
}

// Never above the cruise speed.
inline float stepCellArcSpeed(const StepCell &sc, const StepCellParams &p)
{
    const float v = stepCellArcChained(sc, p) ? p.arc.chainSpeedMmS : p.arc.speedMmS;
    return v < p.cruiseMmS ? v : p.cruiseMmS;
}

inline bool stepCellCanBrakeToArc(const StepCell &sc, const StepCellParams &p, float lengthMm)
{
    const float va = stepCellArcSpeed(sc, p);
    const float v = sc.straight.refSpeedMmS;
    const float needed =
        v > va && planDecel(p.plan) > 0.0f ? (v * v - va * va) / (2.0f * planDecel(p.plan)) : 0.0f;
    return needed <= lengthMm;
}

// From rest into a corner in the next tile, go no faster than the arc: speeding up gains almost
// nothing and the robot came in wide.
inline void stepCellCapRestLeg(StepCell &sc, const StepCellParams &p)
{
    const float cap =
        p.arc.restLegSpeedMmS > 0.0f && p.arc.restLegSpeedMmS < stepCellArcSpeed(sc, p)
            ? p.arc.restLegSpeedMmS
            : stepCellArcSpeed(sc, p);
    if (sc.straight.targetMm - sc.originMm <= p.arc.restLegCapMm && sc.straight.vMaxMmS > cap) {
        sc.straight.vMaxMmS = cap;
    }
}

// The last new front readings and where each was taken. Kept across moves: an entry's readings
// come while the arc before it ends.
struct FrontTrail {
    static constexpr uint8_t kSize = 3;
    float distMm[kSize] = {};
    uint16_t frontMm[kSize] = {}; // 0 = none
    int16_t headingDeg[kSize] = {};
    uint8_t newest = 0;
};

inline void frontTrailPush(FrontTrail &t, const MotionFeedback &fb, const WallView &wv)
{
    if (!wv.frontValid || wv.frontMm == t.frontMm[t.newest]) {
        return;
    }
    t.newest = static_cast<uint8_t>((t.newest + 1) % FrontTrail::kSize);
    t.distMm[t.newest] = fb.distMm;
    t.frontMm[t.newest] = wv.frontMm;
    t.headingDeg[t.newest] = static_cast<int16_t>(headingWrapDeg(fb.headingDeg));
}

// Where on the odometer the robot is `expectedMm` from the wall, by the newest two readings that
// fit (ArcParams). False: fewer than two, or they differ.
inline bool frontTrailPlace(const FrontTrail &t, const ArcParams &a, float headingDeg,
                            float expectedMm, float plannedMm, float &atMm)
{
    float first = 0.0f;
    bool have = false;
    for (uint8_t i = 0; i < FrontTrail::kSize; ++i) {
        const uint8_t k =
            static_cast<uint8_t>((t.newest + FrontTrail::kSize - i) % FrontTrail::kSize);
        if (t.frontMm[k] == 0 || absf(headingWrapDeg(static_cast<float>(t.headingDeg[k]) -
                                                     headingDeg)) > a.fixSquareDeg) {
            continue;
        }
        const float at = t.distMm[k] + static_cast<float>(t.frontMm[k]) - expectedMm;
        if (absf(at - plannedMm) > a.fixGateMm) {
            continue; // another wall, or a stray echo
        }
        if (!have) {
            first = at;
            have = true;
            continue;
        }
        if (absf(at - first) > a.fixAgreeMm) {
            return false;
        }
        atMm = 0.5f * (at + first);
        return true;
    }
    return false;
}

inline void stepCellContinueToArc(StepCell &sc, const StepCellParams &p)
{
    sc.afterArc = false; // a whole tile of straight lies behind
    const float add = stepCellPitch(sc, p) - stepCellArcEntryShortMm(sc, p);
    straightExtend(sc.straight, add, stepCellArcSpeed(sc, p));
    sc.plannedMm += add;
    stepCellClearCell(sc);
    sc.arcApproach = true;
}

// Only an arc approach ends short of a centre.
inline float stepCellEndShortMm(const StepCell &sc, const StepCellParams &p)
{
    return sc.arcApproach ? stepCellArcEntryShortMm(sc, p) : 0.0f;
}

inline float stepCellEndSpeed(const StepCell &sc, const StepCellParams &p)
{
    return sc.arcApproach ? stepCellArcSpeed(sc, p) : 0.0f;
}

inline void stepCellBeginToArc(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                               float headingRefDeg)
{
    sc.afterArc = false;
    sc.exitSideMm = 0.0f;
    step_detail::begin(sc, p, fb, headingRefDeg,
                       stepCellPitch(sc, p) - stepCellArcEntryShortMm(sc, p));
    sc.straight.vEndMmS = stepCellArcSpeed(sc, p);
    sc.originMm = fb.distMm;
    sc.cells = 0; // no centre is planned: the move ends short of the corner tile's
    sc.arcApproach = true;
    stepCellCapRestLeg(sc, p);
}

// Off the centre line, + right: the walls' word, else what the last arc left.
inline float stepCellSideMm(const StepCell &sc, const StepCellParams &p)
{
    const float side = sc.sideSeen ? sc.sideMm : sc.exitSideMm;
    return clampSymmetric(side, p.sideMaxMm);
}

// After an arc that ended at `endMm` on `refMm`: to the next arc's entry (`toArc`) or the next
// centre. `aheadMm`: how much farther along than the odometer says the arc put the robot, having
// been entered off centre; `exitSideMm`: how far off centre it comes out.
inline void stepCellBeginAfterArc(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                                  float endMm, float refMm, float refSpeedMmS, float headingRefDeg,
                                  float radiusMm, bool toArc, float aheadMm = 0.0f,
                                  float exitSideMm = 0.0f)
{
    sc.afterArc = true;
    const float pitch = stepCellPitch(sc, p);
    const float legMm =
        (toArc ? pitch - radiusMm - stepCellArcEntryShortMm(sc, p) : pitch - radiusMm) - aheadMm;
    float distMm = endMm - refMm + legMm;   // from the reference to the leg's end
    distMm = distMm > 0.0f ? distMm : 0.0f; // a short leg behind the reference is not a reverse
    step_detail::begin(sc, p, fb, headingRefDeg, distMm); // the per-cell state; the move below
    straightBeginFrom(sc.straight, refMm, refSpeedMmS, distMm, p.cruiseMmS,
                      toArc ? stepCellArcSpeed(sc, p) : 0.0f, headingRefDeg);
    sc.plannedMm = sc.straight.targetMm;
    sc.originMm = endMm - radiusMm - aheadMm;
    sc.cells = toArc ? 0 : 1;
    sc.arcApproach = toArc;
    sc.exitSideMm = exitSideMm;
    sc.straight.unwindUntilMm = endMm + pitch;
}

// Cells covered since the move began: those planned, less those still half a tile or more ahead.
// The centres follow the measured boundaries, so tiles off size are counted right.
inline int stepCellCells(const StepCell &sc, const StepCellParams &p, const MotionFeedback &fb)
{
    const float pitch = stepCellPitch(sc, p);
    const float behind = (sc.plannedMm - fb.distMm) / pitch; // centres still ahead, in tiles
    int cells = static_cast<int>(sc.cells);
    if (behind > 0.5f) {
        cells -= static_cast<int>(behind + 0.5f);
    } else if (behind < -0.5f) {
        cells += static_cast<int>(-behind + 0.5f); // ran on past the planned centre
    }
    return cells; // negative once backed up behind where the move began
}

// Degrees to subtract from the gyro heading. 0 until the next stretch earns another.
inline float stepCellTakeHeadingFix(StepCell &sc)
{
    const float fix = sc.snapDeg;
    sc.snapDeg = 0.0f;
    return fix;
}

namespace step_detail
{

inline void vote(uint8_t (&v)[3], bool valid, bool present)
{
    const uint8_t i = !valid ? 2 : (present ? 0 : 1);
    if (v[i] < 255) {
        ++v[i];
    }
}

// No echo counts as present.
inline bool verdict(const uint8_t (&v)[3], bool &unreliable)
{
    if (v[0] == 0 && v[1] == 0 && v[2] > 0) {
        unreliable = true;
    }
    return v[0] > 0 ? v[0] >= v[1] : v[1] == 0;
}

inline bool heard(const uint8_t (&v)[3])
{
    return v[0] > 0 || v[1] > 0;
}

// Take in the front echo; true while the move should wait for a pair. Only two agreeing echoes
// move the wall. The wall is kept as an odometer position, so a quiet sensor (dead zone below
// ~114 mm, dropout) does not lose it. With no pair within blindMs the wall is in the dead zone.
inline bool frontLogic(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                       const WallView &wv, uint16_t dtMs)
{
    const bool echo = wv.frontValid;
    const bool fresh = echo && (!sc.haveFront || wv.frontMm != sc.lastFrontMm);
    // A still reading that outlasts a refresh was confirmed: else a stopped move never pairs.
    if (fresh || !echo) {
        sc.sameMs = 0;
    } else {
        sc.sameMs = satAddU16(sc.sameMs, dtMs);
    }
    if (echo && !fresh && sc.haveFront && !sc.haveWall &&
        static_cast<float>(sc.sameMs) >= 1.5f * p.echoMs) {
        sc.frontAgreed = true;
        sc.wallMm = sc.candidateMm;
        sc.haveWall = true;
    }
    if (fresh) {
        const float candidate = fb.distMm + (static_cast<float>(wv.frontMm) - p.frontStopMm);
        sc.frontAgreed = sc.haveFront && absf(candidate - sc.candidateMm) <= p.frontAgreeMm;
        sc.candidateMm = candidate;
        sc.lastFrontMm = wv.frontMm;
        sc.haveFront = true;
        if (sc.frontAgreed) {
            sc.wallMm = candidate;
            sc.haveWall = true;
        }
    }

    const float believed = stepCellPitch(sc, p) * 0.5f; // a bigger correction is something else
    if (!sc.haveWall) {
        // No pair yet: an echo well clear of the stop point is enough to go on, else wait at rest.
        const bool clear = sc.haveFront && sc.lastFrontMm > p.frontStopMm + p.sampleLeadMm;
        if (clear || p.blindMs == 0 || sc.openAhead) {
            return false;
        }
        sc.blindMs = satAddU16(sc.blindMs, dtMs);
        if (sc.blindMs < p.blindMs) {
            return true;
        }
        sc.blocked = true; // no word from the front sensor: a wall in the dead zone, or a dead one
        straightRetarget(sc.straight, fb.distMm, 0.0f, planDecel(p.plan));
        return false;
    }

    // On an arc approach the target is `radius` short of the stop point.
    const float shortOf = stepCellEndShortMm(sc, p);
    const float vEnd = stepCellEndSpeed(sc, p);
    const float v = sc.straight.refSpeedMmS > 0.0f ? sc.straight.refSpeedMmS : 0.0f;
    const float brakeMm = planDecel(p.plan) > 0.0f && v > vEnd
                              ? (v * v - vEnd * vEnd) / (2.0f * planDecel(p.plan))
                              : 0.0f;
    // An arc's entry is placed from the first steady echo; a stop only within braking distance.
    const bool inside =
        sc.arcApproach || sc.wallMm - shortOf <= fb.distMm + brakeMm + v * p.echoMs * 0.001f;
    const bool confirmed =
        !sc.arcApproach && sc.wallsReady && sc.walls.front && sc.lastFrontMm < p.wall.frontMm;
    if (!inside && !confirmed) {
        return false;
    }
    // Only a new agreeing echo moves the smoothed position.
    if (!sc.haveAnchor || (fresh && sc.frontAgreed)) {
        sc.anchorMm =
            sc.haveAnchor ? sc.anchorMm + p.anchorFilter * (sc.wallMm - sc.anchorMm) : sc.wallMm;
        sc.haveAnchor = true;
    }
    const float shift = sc.anchorMm - shortOf - sc.straight.targetMm;
    if (inside && sc.arcApproach) {
        // Only the corner's own wall, within `believed` of the plan: measured from the target, the
        // anchor creeps out to a farther wall.
        const float fromPlan = sc.anchorMm - shortOf - sc.plannedMm;
        if (sc.arcWallAhead && fromPlan > -believed && fromPlan < believed) {
            straightRetarget(sc.straight, sc.anchorMm - shortOf, vEnd, planDecel(p.plan));
        }
    } else if (inside && shift < 0.0f) {
        sc.blocked = sc.blocked || shift <= -believed;
        straightRetarget(sc.straight, sc.anchorMm, 0.0f, planDecel(p.plan));
    } else if (confirmed && shift > -believed && shift < believed) {
        straightRetarget(sc.straight, sc.anchorMm, 0.0f, planDecel(p.plan));
    }
    return false;
}

// Along one wall mode, the lateral error changes at the rate of the robot's heading against the
// corridor. The slope puts the corridor in the gyro frame; a share of the difference from the
// grid heading is handed back as a correction and taken out of the steer's bias.
inline void headingSnap(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                        const WallView &wv)
{
    const float d = fb.distMm - sc.lastDistMm;
    sc.lastDistMm = fb.distMm;
    float err = 0.0f;
    const WallMode mode = sc.steer.mode;
    if (mode == WallMode::None || d <= 0.0f || !wallCenterError(wv, p.wall, err)) {
        trackReset(sc);
        return;
    }
    if (mode != sc.trackMode) {
        trackReset(sc);
        sc.trackMode = mode;
        sc.trackStartMm = fb.distMm;
    }
    const float s = fb.distMm - sc.trackStartMm;
    ++sc.trackN;
    sc.trackS += s;
    sc.trackY += err;
    sc.trackSS += s * s;
    sc.trackSY += s * err;
    sc.trackH += headingWrapDeg(fb.headingDeg - sc.straight.headingRefDeg);
    if (s < p.snapMm || sc.trackN < 10) {
        return;
    }
    const float n = static_cast<float>(sc.trackN);
    const float denom = n * sc.trackSS - sc.trackS * sc.trackS;
    if (denom > 1.0f) {
        const float slope = (n * sc.trackSY - sc.trackS * sc.trackY) / denom; // mm of error per mm
        // Error is positive right of centre, so a heading CCW of the corridor lowers it.
        const float againstCorridorDeg = -atanf(slope) * 57.29578f;
        const float frameErrDeg = sc.trackH / n - againstCorridorDeg;
        if (absf(frameErrDeg) >= p.snapMinDeg && absf(frameErrDeg) <= p.snapMaxDeg) {
            const float fix = p.snapGain * frameErrDeg;
            sc.snapDeg += fix;
            wallSteerShiftFrame(sc.steer, -fix);
            sc.steer.biasDeg -= fix;
        }
    }
    trackReset(sc);
}

// A side wall's end or start marks the tile boundary. The sensor leads the axle and its beam
// widens with distance, so correct for both; the centre is half a tile on, and the spacing of
// boundaries teaches the tile size.
inline void takeEdge(StepCell &sc, const StepCellParams &p, int side, const EdgeEvent &ev)
{
    const float pitch = stepCellPitch(sc, p);
    const float face = static_cast<float>(ev.wallMm) - p.sideFaceMm[side];
    const float reach = (face > 0.0f ? face : 0.0f) * p.edgeBeamTan;
    const float boundary = ev.distMm + p.sideForwardMm + (ev.rising ? reach : -reach);
    const float shortOf = stepCellEndShortMm(sc, p);
    const float vEnd = stepCellEndSpeed(sc, p);
    const float expected = sc.straight.targetMm + shortOf - 0.5f * pitch;
    const float off = boundary - expected;
    if (off > p.edgeGateMm || off < -p.edgeGateMm) {
        return;
    }
    if (sc.haveBoundary) {
        const float span = boundary - sc.lastBoundaryMm;
        const float tiles = span / pitch;
        if (tiles > 0.5f) {
            const float measured = span / static_cast<float>(static_cast<int>(tiles + 0.5f));
            if (measured >= p.pitchMinMm && measured <= p.pitchMaxMm) {
                sc.pitchEstMm = pitch + p.pitchGain * (measured - pitch);
            }
        }
    }
    if (sc.haveBoundary && boundary - sc.lastBoundaryMm < 0.5f * pitch) {
        // The other side's edge of the same boundary: average them.
        const float mean = 0.5f * (boundary + sc.lastBoundaryMm);
        const float before = sc.straight.targetMm;
        straightRetarget(sc.straight, before + (mean - sc.lastBoundaryMm), vEnd, planDecel(p.plan));
        sc.plannedMm += sc.straight.targetMm - before;
        sc.lastBoundaryMm = mean;
        return;
    }
    const float before = sc.straight.targetMm;
    straightRetarget(sc.straight, boundary + 0.5f * stepCellPitch(sc, p) - shortOf, vEnd,
                     planDecel(p.plan));
    sc.plannedMm += sc.straight.targetMm - before;
    sc.lastBoundaryMm = boundary;
    sc.haveBoundary = true;
    if (sc.boundaries < 0xFFFF) {
        ++sc.boundaries;
    }
}

// Watch for side wall edges while the cell is not yet decided.
inline void watchEdges(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                       const WallView &wv)
{
    if (p.edgeGateMm <= 0.0f) {
        return;
    }
    const bool valid[2] = {wv.leftValid, wv.rightValid};
    const uint16_t mm[2] = {wv.leftMm, wv.rightMm};
    for (int side = 0; side < 2; ++side) {
        EdgeEvent ev;
        if (sideEdgeStep(sc.edges[side], valid[side], mm[side], fb.distMm, p.edge, ev) &&
            !sc.wallsReady && fb.speedMmS > 0.0f) {
            // The side median lags one refresh: take back that travel.
            ev.distMm -= fb.speedMmS * p.echoMs * 0.001f;
            takeEdge(sc, p, side, ev);
        }
    }
}

} // namespace step_detail

inline MoveStatus stepCellStep(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                               const WallView &wv, uint16_t dtMs, MotionTarget &out)
{
    using namespace step_detail;

    watchEdges(sc, p, fb, wv);
    const float remaining = sc.straight.targetMm - fb.distMm;

    // Vote while the centre is lead..lead+window ahead.
    if (!sc.wallsReady && remaining <= p.sampleLeadMm + p.sampleWindowMm) {
        vote(sc.votes[0], wv.frontValid, wv.front);
        vote(sc.votes[1], wv.leftValid, wv.left);
        vote(sc.votes[2], wv.rightValid, wv.right);
        if (remaining <= p.sampleLeadMm) {
            sc.walls.front = verdict(sc.votes[0], sc.walls.unreliable);
            sc.walls.left = verdict(sc.votes[1], sc.walls.unreliable);
            sc.walls.right = verdict(sc.votes[2], sc.walls.unreliable);
            sc.walls.frontHeard = heard(sc.votes[0]);
            sc.walls.leftHeard = heard(sc.votes[1]);
            sc.walls.rightHeard = heard(sc.votes[2]);
            sc.wallsReady = true;
        }
    }

    const bool hold = p.frontStopMm > 0.0f && frontLogic(sc, p, fb, wv, dtMs);

    const float trim = wallSteerTrim(sc.steer, wv, p.wall, fb.headingDeg, dtMs);
    if (sc.steer.mode == WallMode::Both && fb.distMm - sc.sideFromMm >= p.sideSettleMm &&
        absf(headingWrapDeg(fb.headingDeg - sc.straight.headingRefDeg)) <= p.sideSquareDeg) {
        sc.sideMm = sc.steer.filtMm;
        sc.sideSeen = true;
    }
    if (hold) {
        out.distRefMm = fb.distMm;
        out.speedRefMmS = 0.0f;
        out.headingRefDeg = headingWrapDeg(sc.straight.headingRefDeg + trim);
        out.yawRateRefDps = 0.0f;
        out.pivot = false;
        out.newMove = true; // nothing is moving: no integral to carry
        return MoveStatus::Running;
    }
    headingSnap(sc, p, fb, wv);
    return straightStep(sc.straight, p.plan, fb, trim, dtMs, out);
}

// Reverse one of the `tiles` the last move covered. The length is what that move really drove
// per tile, so the arena's tile size is used and odometer error cancels.
inline void stepCellBeginBack(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                              float headingRefDeg, uint8_t tiles)
{
    const float pitch = stepCellPitch(sc, p);
    float length = tiles > 0 ? (fb.distMm - sc.originMm) / static_cast<float>(tiles) : pitch;
    const float longest = pitch + p.backMaxOverMm;
    length = length > longest ? longest : length;
    straightBegin(sc.straight, fb, -length, p.cruiseMmS, 0.0f, headingRefDeg);
}

// One tick of the reverse: the same wall steering with the two sides swapped, since backing
// turns its effect round.
inline MoveStatus stepCellBackStep(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                                   const WallView &wv, uint16_t dtMs, MotionTarget &out)
{
    WallView swapped = wv;
    swapped.left = wv.right;
    swapped.right = wv.left;
    swapped.leftValid = wv.rightValid;
    swapped.rightValid = wv.leftValid;
    swapped.leftMm = wv.rightMm;
    swapped.rightMm = wv.leftMm;
    const float trim = wallSteerTrim(sc.steer, swapped, p.wall, fb.headingDeg, dtMs);
    return straightStep(sc.straight, p.plan, fb, trim, dtMs, out);
}
