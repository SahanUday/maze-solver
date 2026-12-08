// ============================================================================
//  StepCell.h  --  drive from one cell centre to the next, reading its walls on the
//  way. No hardware, no Arduino.h - testable under env:native.
//
//  Runs to the centre of the next cell. `sampleLeadMm` before it, the cell's three walls
//  have been voted on and `wallsReady` is up; the caller answers with
//    stepCellContinue()  roll on through the centre into the next cell, or
//    nothing             the move stops on the centre.
//  The tiles are not one size: where a side wall ends or begins is the boundary of the tile ahead,
//  and moves its centre there (sense/WallEdge.h); the spacing of those boundaries is the tile size
//  used where none is seen. A wall ahead moves the stop onto the front reading. The corridor's
//  direction, measured along the walls, is handed back as a correction to the gyro heading:
//  stepCellTakeHeadingFix().
//  Where the tile after is a corner taken as an arc, the move ends at the arc's entry instead,
//  rolling at the arc's speed: stepCellBeginToArc(), stepCellContinueToArc(),
//  stepCellBeginAfterArc().
//  A finished move can be driven back a tile at a time: stepCellBeginBack(), stepCellBackStep().
//  docs/architecture/modules/step_cell.md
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
    float edgeBeamTan = 0.0f;                 // tan(SIDE_EDGE_BEAM_DEG)
    float sideFaceMm[2] = {US_OFFSET_LEFT_MM, US_OFFSET_RIGHT_MM}; // face out from the centreline
    float pitchMinMm = TILE_PITCH_MIN_MM;
    float pitchMaxMm = TILE_PITCH_MAX_MM;
    float pitchGain = PITCH_LEARN_GAIN;
    // Corners taken as arcs instead of a stop and a pivot (the explorer's drive to a tile on a
    // frozen map). Off unless the caller turns it on.
    ArcParams arc;
};
static_assert(SIDE_EDGE_BEAM_DEG == 0.0f, "edgeBeamTan holds tan(SIDE_EDGE_BEAM_DEG): update both");

// A sensor that heard no echo all window is reported as a wall (the safe answer) and is not
// `heard`: its reading says nothing, so a caller that keeps "not heard" apart from "open" uses the
// flags.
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
    // The move ended short of its cell: a wall stood inside the stop distance, or no front echo
    // came at all. The map must not advance on it.
    bool blocked = false;
    // The odometer position the move left (a cell centre) and the centre it is planned to reach.
    float originMm = 0.0f;
    float plannedMm = 0.0f;
    // Latest front echo, placed on the odometer where the robot would stand with it at
    // frontStopMm. The position is the one the echo CHANGED at, not the current tick's.
    uint16_t lastFrontMm = 0;
    float candidateMm = 0.0f;
    bool haveFront = false;   // an echo has come this move
    bool frontAgreed = false; // the latest echo put the wall where the one before did
    // Where the last agreeing echoes put the wall's stop point. It stays true when the sensor goes
    // quiet: the wall does not move, the odometer does.
    float wallMm = 0.0f;
    bool haveWall = false;
    float anchorMm = 0.0f; // the stop, smoothed over the agreeing echoes
    bool haveAnchor = false;
    uint16_t blindMs = 0; // time spent waiting at the start for the front sensor
    // The caller knows the way ahead is open to beyond the sensor's range (a side sensor measured
    // it): silence from the front is then no sign of a wall in the dead zone, and the move does
    // not wait for an echo.
    bool openAhead = false;
    uint16_t sameMs = 0; // how long the front reading has stood unchanged
    // Heading correction owed to the caller, and the stretch it is measured over: the lateral
    // error against the odometer along one wall mode (a least-squares line), and the mean heading.
    float snapDeg = 0.0f;
    WallMode trackMode = WallMode::None;
    float lastDistMm = 0.0f;
    float trackStartMm = 0.0f;
    uint16_t trackN = 0;
    float trackS = 0.0f, trackY = 0.0f, trackSS = 0.0f, trackSY = 0.0f, trackH = 0.0f;
    // Tile boundaries. The tile size learned so far (0: none yet, the expected pitch is used); the
    // cells this move has been planned through; the side walls' edge trackers (left, right); the
    // last boundary taken this move, and how many were taken.
    float pitchEstMm = 0.0f;
    uint8_t cells = 0;
    SideEdge edges[2];
    float lastBoundaryMm = 0.0f;
    bool haveBoundary = false;
    uint16_t boundaries = 0; // since the explorer began
    // The move ends at the entry of an arc (a corner tile's centreline, `arc.radiusMm` before its
    // centre) and arrives at the arc's speed, not at rest. A wall ahead, or a side edge seen before
    // the walls are sampled, moves the entry.
    bool arcApproach = false;
    // The corner tile of that arc has a wall straight on: the wall the front sensor sees is the
    // corner's own, and places the entry. False when the corner is open ahead (a junction): the
    // wall seen is a tile or more beyond it, and would put the arc that much late.
    bool arcWallAhead = true;
};

// The tile size the step plans with: the learned one, or the expected one before any.
inline float stepCellPitch(const StepCell &sc, const StepCellParams &p)
{
    return sc.pitchEstMm > 0.0f ? sc.pitchEstMm : p.pitchMm;
}

// The per-cell state, cleared on begin and on continue.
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
}

} // namespace step_detail

// Begin a move to the centre of the next cell along `headingRefDeg`.
inline void stepCellBegin(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                          float headingRefDeg)
{
    step_detail::begin(sc, p, fb, headingRefDeg, stepCellPitch(sc, p));
    sc.originMm = fb.distMm;
}

// Begin again toward the centre a blocked move was planned to reach (stepCellRemainingMm()).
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

// The next cell is straight on: roll through this centre and read the cell after it.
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

// The radius an arc through a tile of this pitch has: the one asked for, never more than half the
// pitch (the arc would leave the tile), or half the pitch.
inline float stepCellArcRadius(const StepCell &sc, const StepCellParams &p)
{
    const float half = 0.5f * stepCellPitch(sc, p);
    return p.arc.radiusMm > 0.0f && p.arc.radiusMm < half ? p.arc.radiusMm : half;
}

// The speed the move in arrives at, and the arc holds: never above the cruise speed.
inline float stepCellArcSpeed(const StepCellParams &p)
{
    return p.arc.speedMmS < p.cruiseMmS ? p.arc.speedMmS : p.cruiseMmS;
}

// Whether a move running at its reference speed can still brake to the arc's speed by an entry
// `lengthMm` on: the corner was found too late for it, and takes the stop and the pivot instead.
inline bool stepCellCanBrakeToArc(const StepCell &sc, const StepCellParams &p, float lengthMm)
{
    const float va = stepCellArcSpeed(p);
    const float v = sc.straight.refSpeedMmS;
    const float needed =
        v > va && p.plan.accelMmS2 > 0.0f ? (v * v - va * va) / (2.0f * p.plan.accelMmS2) : 0.0f;
    return needed <= lengthMm;
}

// The next cell is straight on and the one after it is a corner taken as an arc: roll through this
// centre as far as the arc's entry, `radius` short of that corner tile's centre, and arrive there
// at the arc's speed.
inline void stepCellContinueToArc(StepCell &sc, const StepCellParams &p)
{
    const float add = stepCellPitch(sc, p) - stepCellArcRadius(sc, p);
    straightExtend(sc.straight, add, stepCellArcSpeed(p));
    sc.plannedMm += add;
    stepCellClearCell(sc);
    sc.arcApproach = true;
}

// Begin from a centre, at rest, to the entry of an arc through the next tile.
inline void stepCellBeginToArc(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                               float headingRefDeg)
{
    step_detail::begin(sc, p, fb, headingRefDeg, stepCellPitch(sc, p) - stepCellArcRadius(sc, p));
    sc.straight.vEndMmS = stepCellArcSpeed(p);
    sc.originMm = fb.distMm;
    sc.cells = 0; // no centre is planned: the move ends short of the corner tile's
    sc.arcApproach = true;
}

// Begin where an arc ended: `endMm` on the odometer, on the arc's reference (`refMm`, which is
// ahead of it by the following error). `toArc`: the next corner is an arc too, `gapMm` on (the tile
// pitch less two radii); otherwise to the centre of the tile ahead, `radius` on from where the arc
// left the corner tile's centre.
inline void stepCellBeginAfterArc(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                                  float endMm, float refMm, float refSpeedMmS, float headingRefDeg,
                                  float radiusMm, bool toArc)
{
    const float pitch = stepCellPitch(sc, p);
    const float legMm = toArc ? pitch - 2.0f * radiusMm : pitch - radiusMm;
    const float distMm = endMm - refMm + legMm;           // from the reference to the leg's end
    step_detail::begin(sc, p, fb, headingRefDeg, distMm); // the per-cell state; the move below
    straightBeginFrom(sc.straight, refMm, refSpeedMmS, distMm, p.cruiseMmS,
                      toArc ? stepCellArcSpeed(p) : 0.0f, headingRefDeg);
    sc.plannedMm = sc.straight.targetMm;
    sc.originMm = endMm - radiusMm;
    sc.cells = toArc ? 0 : 1;
    sc.arcApproach = toArc;
}

// Whole cells the robot has covered since the move began: the cells it was planned through, less
// those whose centre is still half a tile or more ahead (a move that stopped short on a wall's stop
// point, or was blocked). The planned centres follow the measured boundaries, so a long run on
// tiles larger or smaller than expected is still counted right.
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

// Signed distance still to the centre the move was planned to reach.
inline float stepCellRemainingMm(const StepCell &sc, const MotionFeedback &fb)
{
    return sc.plannedMm - fb.distMm;
}

// Degrees to subtract from the gyro heading (headingSet(hd, hd.deg - fix)): the wall steer has
// learned, steady on the walls, how far the heading frame is from the corridor. Taking it returns
// 0 until the next stretch earns another.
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

// Present when seen at least as often as open; a sensor with no echo counts as present.
inline bool verdict(const uint8_t (&v)[3], bool &unreliable)
{
    if (v[0] == 0 && v[1] == 0 && v[2] > 0) {
        unreliable = true;
    }
    return v[0] > 0 ? v[0] >= v[1] : v[1] == 0;
}

// Some present or open vote: an echo was heard.
inline bool heard(const uint8_t (&v)[3])
{
    return v[0] > 0 || v[1] > 0;
}

// Take in the front echo; true while the move should wait for a pair. Only an echo that
// agrees with the one before it moves the wall, so a stray reading cannot. A wall the robot can no
// longer stop short of the stop point for (braking distance and one echo of travel included) is a
// safety stop: any amount, shortening only. A wall this cell's vote confirmed is a drift
// correction, believed only while small.
//
// The wall is kept as a position on the odometer, so a sensor gone quiet (the dead zone below
// ~114 mm from the axle, a dropout) does not make it vanish. A move with no agreeing pair of echoes
// yet is held at rest until one forms; if none does within blindMs the wall is taken to be inside
// the dead zone.
inline bool frontLogic(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                       const WallView &wv, uint16_t dtMs)
{
    const bool echo = wv.frontValid;
    const bool fresh = echo && (!sc.haveFront || wv.frontMm != sc.lastFrontMm);
    // A reading that has stood unchanged past a refresh period was met by another echo that agrees
    // (a still robot at 300 mm reads sd 0.0): without it a stopped move never forms a pair.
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
        // No pair of echoes agree yet. An echo well clear of the stop point is enough to go on; if
        // not, wait at rest for one, and if none comes the wall is in the dead zone.
        const bool clear = sc.haveFront && sc.lastFrontMm > p.frontStopMm + p.sampleLeadMm;
        if (clear || p.blindMs == 0 || sc.openAhead) {
            return false;
        }
        sc.blindMs = satAddU16(sc.blindMs, dtMs);
        if (sc.blindMs < p.blindMs) {
            return true;
        }
        sc.blocked = true; // no word from the front sensor: a wall in the dead zone, or a dead one
        straightRetarget(sc.straight, fb.distMm, 0.0f, p.plan.accelMmS2);
        return false;
    }

    // On the way to an arc the move ends `radius` short of the corner tile's stop point, rolling at
    // the arc's speed, so the wall ahead is that much nearer a stop and the braking is to the
    // speed.
    const float shortOf = sc.arcApproach ? stepCellArcRadius(sc, p) : 0.0f;
    const float vEnd = sc.arcApproach ? stepCellArcSpeed(p) : 0.0f;
    const float v = sc.straight.refSpeedMmS > 0.0f ? sc.straight.refSpeedMmS : 0.0f;
    const float brakeMm = p.plan.accelMmS2 > 0.0f && v > vEnd
                              ? (v * v - vEnd * vEnd) / (2.0f * p.plan.accelMmS2)
                              : 0.0f;
    // An arc's approach is not a stop: the wall places its entry as soon as its echo is steady,
    // however far off, where a stop acts only once the wall is within braking distance.
    const bool inside =
        sc.arcApproach || sc.wallMm - shortOf <= fb.distMm + brakeMm + v * p.echoMs * 0.001f;
    const bool confirmed =
        !sc.arcApproach && sc.wallsReady && sc.walls.front && sc.lastFrontMm < p.wall.frontMm;
    if (!inside && !confirmed) {
        return false;
    }
    // Only a new agreeing echo moves the smoothed position; between echoes it holds.
    if (!sc.haveAnchor || (fresh && sc.frontAgreed)) {
        sc.anchorMm =
            sc.haveAnchor ? sc.anchorMm + p.anchorFilter * (sc.wallMm - sc.anchorMm) : sc.wallMm;
        sc.haveAnchor = true;
    }
    const float shift = sc.anchorMm - shortOf - sc.straight.targetMm;
    if (inside && sc.arcApproach) {
        // The arc's entry is where the wall says, either way: its tile is not to be stopped short
        // of. Only the corner's own wall says it, and only within half a tile of the planned entry
        // in all: measured against the target, a smoothed anchor creeping out to a farther wall
        // (seen past an open corner) passes the bound a step at a time and carries the arc a tile
        // on.
        const float fromPlan = sc.anchorMm - shortOf - sc.plannedMm;
        if (sc.arcWallAhead && fromPlan > -believed && fromPlan < believed) {
            straightRetarget(sc.straight, sc.anchorMm - shortOf, vEnd, p.plan.accelMmS2);
        }
    } else if (inside && shift < 0.0f) {
        sc.blocked = sc.blocked || shift <= -believed;
        straightRetarget(sc.straight, sc.anchorMm, 0.0f, p.plan.accelMmS2);
    } else if (confirmed && shift > -believed && shift < believed) {
        straightRetarget(sc.straight, sc.anchorMm, 0.0f, p.plan.accelMmS2);
    }
    return false;
}

// The corridor's direction, measured: along one wall mode the lateral error changes at the rate of
// the robot's heading against it, whatever the controller is doing. Fitted over a stretch, that
// slope puts the corridor in the gyro frame, and its distance from the grid heading is the frame's
// error (drift, scale, a turn short of its target). A share of it is handed to the caller as a
// heading correction, and taken out of the steer's bias, which was making up for it.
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

// A side wall's edge seen: the boundary of the tile the move is driving to, if it lies near where
// that boundary was expected. The sensor is ahead of the axle and its beam reaches the wall's end
// before it gets there and after it has passed (by the wall's distance times the beam's tangent),
// so the boundary, as the odometer has the axle on it, is the edge plus the sensor's lead, less
// that reach for an end and plus it for a beginning. The tile's centre is then half a tile on; the
// spacing from the last boundary teaches the tile size.
inline void takeEdge(StepCell &sc, const StepCellParams &p, int side, const EdgeEvent &ev)
{
    const float pitch = stepCellPitch(sc, p);
    const float face = static_cast<float>(ev.wallMm) - p.sideFaceMm[side];
    const float reach = (face > 0.0f ? face : 0.0f) * p.edgeBeamTan;
    const float boundary = ev.distMm + p.sideForwardMm + (ev.rising ? reach : -reach);
    // On the way to an arc the move ends `radius` short of the corner tile's centre, at the arc's
    // speed.
    const float shortOf = sc.arcApproach ? stepCellArcRadius(sc, p) : 0.0f;
    const float vEnd = sc.arcApproach ? stepCellArcSpeed(p) : 0.0f;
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
        straightRetarget(sc.straight, before + (mean - sc.lastBoundaryMm), vEnd, p.plan.accelMmS2);
        sc.plannedMm += sc.straight.targetMm - before;
        sc.lastBoundaryMm = mean;
        return;
    }
    const float before = sc.straight.targetMm;
    straightRetarget(sc.straight, boundary + 0.5f * stepCellPitch(sc, p) - shortOf, vEnd,
                     p.plan.accelMmS2);
    sc.plannedMm += sc.straight.targetMm - before;
    sc.lastBoundaryMm = boundary;
    sc.haveBoundary = true;
    if (sc.boundaries < 0xFFFF) {
        ++sc.boundaries;
    }
}

// Watch both side sensors for a wall's edge, while the move runs forward and has not yet decided
// this cell (later, a boundary would move a centre the walls were read for).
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
            // Perception passes a side through the median of its last three echoes, so a change
            // shows one refresh late: take back the travel of one refresh.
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

    // Vote while the centre is lead..lead+window ahead; the verdict lands as the window closes.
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

// Reverse one of the `tiles` the last move covered, still facing the way it drove. The length is
// what that move really drove, per tile still to go back, so the arena's own tile size is used, a
// steady odometer error cancels, and the last tile ends where the move began. At most
// `backMaxOverMm` over the pitch. No least length: raising a short one would take the robot back
// past where the move began. With no tile counted it is the pitch.
inline void stepCellBeginBack(StepCell &sc, const StepCellParams &p, const MotionFeedback &fb,
                              float headingRefDeg, uint8_t tiles)
{
    const float pitch = stepCellPitch(sc, p);
    float length = tiles > 0 ? (fb.distMm - sc.originMm) / static_cast<float>(tiles) : pitch;
    const float longest = pitch + p.backMaxOverMm;
    length = length > longest ? longest : length;
    straightBegin(sc.straight, fb, -length, p.cruiseMmS, 0.0f, headingRefDeg);
}

// One tick of the reverse: the gyro holds the heading, trimmed by the same wall steering as a
// forward move. Backing, a heading to the left carries the robot to the right, so the steering is
// given the two sides swapped. The heading error it learns is the same either way, so the bias
// goes into the reverse from the move before it, and on into the next one.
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
