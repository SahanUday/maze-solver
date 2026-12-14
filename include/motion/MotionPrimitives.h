// ============================================================================
// motion/MotionPrimitives.h  --  Straight, Turn (pivot to a heading) and Arc (a corner without
// stopping) moves. begin, then step once per tick: step writes the MotionTarget and returns a
// MoveStatus. No hardware, no Arduino.h. docs/architecture/modules/motion_primitives.md
// ============================================================================

#pragma once

#include <math.h>
#include <stdint.h>

#include "core/MathUtil.h"
#include "motion/Heading.h"
#include "motion/MotionProfile.h"
#include "motion/MotionTypes.h"

struct PlanParams {
    float accelMmS2 = 0.0f;
    float decelMmS2 = 0.0f; // braking; 0 = accelMmS2
    float turnRateMaxDps = 0.0f;
    float turnAccelDps2 = 0.0f;
    float stepToleranceMm = 0.0f;
    float turnToleranceDeg = 0.0f;
    uint16_t turnSettleMs = 0;
    // Stuck: no new low in the error, by at least progressMin, for patienceMs. 0 = off.
    float progressMinMm = 0.0f;
    float progressMinDeg = 0.0f;
    uint16_t patienceMs = 0;
};

inline float planDecel(const PlanParams &plan)
{
    return plan.decelMmS2 > 0.0f ? plan.decelMmS2 : plan.accelMmS2;
}

enum class MoveStatus : uint8_t {
    Running,
    Done,
    Stuck, // no progress for patienceMs
};

// ---- Progress ----------------------------------------------------------------

// Stuck means no new low in the error for `patienceMs`. Within one step of the tolerance idle
// time is held, so an oscillation through the target still runs out.
struct ProgressWatch {
    float bestErr = 0.0f;
    uint16_t idleMs = 0;
};

constexpr float PROGRESS_NO_LOW = 3.0e38f; // no low yet: the next tick sets one

inline void progressBegin(ProgressWatch &w, float err)
{
    w.bestErr = err;
    w.idleMs = 0;
}

inline void progressRestart(ProgressWatch &w)
{
    progressBegin(w, PROGRESS_NO_LOW);
}

// True once `patienceMs` of idle time has passed; 0 = never.
inline bool progressStep(ProgressWatch &w, float err, float tolerance, float minStep,
                         uint16_t patienceMs, uint16_t dtMs)
{
    if (err <= tolerance + minStep) {
        w.bestErr = err < w.bestErr ? err : w.bestErr;
        return false;
    }
    if (err < w.bestErr - minStep) {
        w.bestErr = err;
        w.idleMs = 0;
    } else {
        w.idleMs = static_cast<uint16_t>(w.idleMs + dtMs);
    }
    return patienceMs > 0 && w.idleMs >= patienceMs;
}

// ---- Straight ----------------------------------------------------------------

struct Straight {
    float targetMm = 0.0f; // absolute odometer position to reach
    bool forward = true;   // direction of travel, fixed at begin
    float refMm = 0.0f;    // where the profile says the robot is
    float refSpeedMmS = 0.0f;
    float vMaxMmS = 0.0f;
    float vEndMmS = 0.0f; // arrival speed; 0 = stop
    float headingRefDeg = 0.0f;
    bool fresh = true; // the next step is the first of the move
    // Up to here on the odometer, a heading integral left by an arc is dropped once the heading
    // crosses over.
    float unwindUntilMm = -1.0e9f;
    ProgressWatch watch;
};

// Carry on a running reference (after an arc), keeping the controller's integrals.
inline void straightBeginFrom(Straight &s, float refMm, float refSpeedMmS, float distMm,
                              float vMaxMmS, float vEndMmS, float headingRefDeg)
{
    s.targetMm = refMm + distMm;
    s.forward = distMm >= 0.0f;
    s.refMm = refMm;
    s.refSpeedMmS = refSpeedMmS;
    s.vMaxMmS = vMaxMmS;
    s.vEndMmS = vEndMmS;
    s.headingRefDeg = headingRefDeg;
    s.fresh = false;
    s.unwindUntilMm = -1.0e9f;
    progressBegin(s.watch, absf(distMm));
}

inline void straightBegin(Straight &s, const MotionFeedback &fb, float distMm, float vMaxMmS,
                          float vEndMmS, float headingRefDeg)
{
    straightBeginFrom(s, fb.distMm, fb.speedMmS, distMm, vMaxMmS, vEndMmS, headingRefDeg);
    s.fresh = true;
}

inline void straightExtend(Straight &s, float addMm, float vEndMmS)
{
    s.targetMm += addMm;
    s.vEndMmS = vEndMmS;
    progressRestart(s.watch);
}

// Replace the finish line. It cannot come closer than the braking distance, and a move never
// reverses.
inline void straightRetarget(Straight &s, float targetMm, float vEndMmS, float accelMmS2)
{
    const float dir = s.forward ? 1.0f : -1.0f;
    const float v = s.refSpeedMmS * dir; // along the move; negative while creeping back
    const float excess = v * v - vEndMmS * vEndMmS;
    const float brakeMm =
        v > 0.0f && excess > 0.0f && accelMmS2 > 0.0f ? excess / (2.0f * accelMmS2) : 0.0f;
    const float nearestMm = s.refMm + dir * brakeMm;
    if (s.forward) {
        const float limit = nearestMm < s.targetMm ? nearestMm : s.targetMm;
        s.targetMm = targetMm > limit ? targetMm : limit;
    } else {
        const float limit = nearestMm > s.targetMm ? nearestMm : s.targetMm;
        s.targetMm = targetMm < limit ? targetMm : limit;
    }
    s.vEndMmS = vEndMmS;
}

inline bool straightPassed(const Straight &s)
{
    return s.forward ? s.refMm >= s.targetMm : s.refMm <= s.targetMm;
}

// `trimDeg` is added to the held heading (wall centring). Done: stopped within tolerance, or past
// the target when passing through.
inline MoveStatus straightStep(Straight &s, const PlanParams &plan, const MotionFeedback &fb,
                               float trimDeg, uint16_t dtMs, MotionTarget &out)
{
    const float dtS = static_cast<float>(dtMs) / 1000.0f;
    s.refSpeedMmS = profileStep(s.refSpeedMmS, s.targetMm - s.refMm, s.vMaxMmS, plan.accelMmS2,
                                s.vEndMmS, dtS, planDecel(plan));
    s.refMm += s.refSpeedMmS * dtS;

    out.distRefMm = s.refMm;
    out.speedRefMmS = s.refSpeedMmS;
    out.headingRefDeg = headingWrapDeg(s.headingRefDeg + trimDeg);
    out.yawRateRefDps = 0.0f;
    out.pivot = false;
    out.unwindTurn = fb.distMm < s.unwindUntilMm;
    out.newMove = s.fresh;
    s.fresh = false;

    float err = s.targetMm - fb.distMm;
    err = absf(err);
    if (s.vEndMmS == 0.0f) {
        if (s.refSpeedMmS == 0.0f && err <= plan.stepToleranceMm) {
            return MoveStatus::Done;
        }
    } else if (straightPassed(s)) {
        return MoveStatus::Done;
    }
    if (progressStep(s.watch, err, plan.stepToleranceMm, plan.progressMinMm, plan.patienceMs,
                     dtMs)) {
        return MoveStatus::Stuck;
    }
    return MoveStatus::Running;
}

// ---- Turn --------------------------------------------------------------------

struct Turn {
    float startHeadingDeg = 0.0f;
    float targetHeadingDeg = 0.0f; // absolute, what the gyro must read at the end
    float deltaDeg = 0.0f;         // signed sweep; its sign picks the direction
    float refAngleDeg = 0.0f;      // sweep done so far, per the profile
    float refRateDps = 0.0f;
    float holdMm = 0.0f; // odometer position held while pivoting
    uint16_t settledMs = 0;
    bool fresh = true; // the next step is the first of the move
    ProgressWatch watch;
};

// CCW positive, within +-180. Both are given: a 180 is ambiguous from the headings alone.
inline void turnBegin(Turn &t, const MotionFeedback &fb, float targetHeadingDeg, float deltaDeg)
{
    t.startHeadingDeg = fb.headingDeg;
    t.targetHeadingDeg = headingWrapDeg(targetHeadingDeg);
    t.deltaDeg = deltaDeg;
    t.refAngleDeg = 0.0f;
    t.refRateDps = 0.0f;
    t.holdMm = fb.distMm;
    t.settledMs = 0;
    t.fresh = true;
    const float startErr = headingWrapDeg(t.targetHeadingDeg - fb.headingDeg);
    progressBegin(t.watch, absf(startErr));
}

inline MoveStatus turnStep(Turn &t, const PlanParams &plan, const MotionFeedback &fb, uint16_t dtMs,
                           MotionTarget &out)
{
    const float dtS = static_cast<float>(dtMs) / 1000.0f;
    t.refRateDps = profileStep(t.refRateDps, t.deltaDeg - t.refAngleDeg, plan.turnRateMaxDps,
                               plan.turnAccelDps2, 0.0f, dtS);
    t.refAngleDeg += t.refRateDps * dtS;

    // Profile stopped: aim at the grid heading, not start + sweep.
    const float left = t.deltaDeg - t.refAngleDeg;
    const bool profileDone = t.refRateDps == 0.0f && left < 1.0f && left > -1.0f;
    out.distRefMm = t.holdMm;
    out.speedRefMmS = 0.0f;
    out.headingRefDeg =
        profileDone ? t.targetHeadingDeg : headingWrapDeg(t.startHeadingDeg + t.refAngleDeg);
    out.yawRateRefDps = t.refRateDps;
    out.pivot = true;
    out.newMove = t.fresh;
    t.fresh = false;

    float err = headingWrapDeg(t.targetHeadingDeg - fb.headingDeg);
    err = absf(err);
    if (profileDone && err <= plan.turnToleranceDeg) {
        t.settledMs = static_cast<uint16_t>(t.settledMs + dtMs);
        if (t.settledMs >= plan.turnSettleMs) {
            return MoveStatus::Done;
        }
    } else {
        t.settledMs = 0;
    }
    if (progressStep(t.watch, err, plan.turnToleranceDeg, plan.progressMinDeg, plan.patienceMs,
                     dtMs)) {
        return MoveStatus::Stuck;
    }
    return MoveStatus::Running;
}

// ---- Arc ---------------------------------------------------------------------

struct ArcParams {
    bool on = false;
    float speedMmS = 0.0f; // held through the corner
    float radiusMm = 0.0f; // 0 = half the tile pitch (the biggest that fits the tile)
    uint8_t chainMax = 1;  // arcs in a row, with no full tile of straight between them
    // Share of the arc at each end over which the turn rate eases in and out (below 0.5; 0 = plain
    // circle). The arc is lengthened to end at the same point.
    float rampFrac = 0.0f;
    // Start this much late: the robot came out of its arcs on the inside of the corner.
    float entryLateMm = 0.0f;
    // A move from rest with its first arc entry within this keeps to the arc speed (0 = never).
    float restLegCapMm = 0.0f;
    // ... at this speed (0 = the arc's).
    float restLegSpeedMmS = 0.0f;
    // An arc straight after an arc: its speed cap and late start (0 = as the others).
    float chainSpeedMmS = 0.0f;
    float chainEntryLateMm = 0.0f;
    // How far toward the outside the robot comes out of an arc; the next one allows for it.
    float exitWideMm = 0.0f;
    // An entry placed by the map's wall ahead, over the odometer's (0 = odometer only): two front
    // readings within fixAgreeMm of each other, within fixGateMm of the plan, taken within
    // fixSquareDeg of the way in, off a wall at most fixTiles beyond the corner tile. A far wall
    // is heard late: an arc fixIntoMm in or less can still be put off.
    float fixGateMm = 0.0f;
    float fixAgreeMm = 0.0f;
    float fixSquareDeg = 0.0f;
    float fixIntoMm = 0.0f;
    uint8_t fixTiles = 0;
};

struct Arc {
    float startMm = 0.0f;  // odometer position where the arc begins
    float targetMm = 0.0f; // ... and where it ends
    float refMm = 0.0f;
    float refSpeedMmS = 0.0f;
    float speedMmS = 0.0f;
    float radiusMm = 1.0f;
    float startHeadingDeg = 0.0f; // the heading it begins on (the grid's, not the measured one)
    float sweepDeg = 0.0f;        // signed, CCW positive: +90 a left, -90 a right
    float rampFrac = 0.0f;        // ArcParams::rampFrac
    ProgressWatch watch;
};

constexpr float ARC_RAD_TO_DEG = 57.29578f;
// A heading this far behind the arc's is a robot held by a wall, wheels still turning.
constexpr float ARC_STUCK_HEADING_DEG = 30.0f;

namespace arc_detail
{

// Share of the sweep done at `u` (0..1): the turn rate ramps over the first `q`, holds, and
// ramps down over the last `q`.
inline float sweepShare(float u, float q)
{
    if (q <= 0.0f) {
        return u;
    }
    const float k = 2.0f * q * (1.0f - q);
    if (u < q) {
        return u * u / k;
    }
    if (u > 1.0f - q) {
        return 1.0f - (1.0f - u) * (1.0f - u) / k;
    }
    return (u - 0.5f * q) / (1.0f - q);
}

inline float sweepRate(float u, float q)
{
    if (q <= 0.0f) {
        return 1.0f;
    }
    if (u < q) {
        return u / (q * (1.0f - q));
    }
    if (u > 1.0f - q) {
        return (1.0f - u) / (q * (1.0f - q));
    }
    return 1.0f / (1.0f - q);
}

// How much longer an eased arc must be than the circle to end on the same point.
inline float lengthScale(float sweepRad, float q)
{
    if (q <= 0.0f) {
        return 1.0f;
    }
    constexpr uint8_t kSlices = 16;
    float circle = 0.0f;
    float eased = 0.0f;
    for (uint8_t i = 0; i < kSlices; ++i) {
        const float u = (static_cast<float>(i) + 0.5f) / kSlices;
        circle += cosf(sweepRad * (u - 0.5f));
        eased += cosf(sweepRad * (sweepShare(u, q) - 0.5f));
    }
    return eased > 0.0f ? circle / eased : 1.0f;
}

} // namespace arc_detail

inline void arcBegin(Arc &a, float entryMm, float refMm, float refSpeedMmS, float speedMmS,
                     float radiusMm, float startHeadingDeg, float sweepDeg, float rampFrac = 0.0f)
{
    a.radiusMm = radiusMm > 1.0f ? radiusMm : 1.0f;
    a.sweepDeg = sweepDeg;
    a.rampFrac = rampFrac > 0.0f ? (rampFrac < 0.49f ? rampFrac : 0.49f) : 0.0f;
    a.startMm = entryMm;
    const float sweepRad = absf(sweepDeg) / ARC_RAD_TO_DEG;
    a.targetMm = entryMm + a.radiusMm * sweepRad * arc_detail::lengthScale(sweepRad, a.rampFrac);
    a.refMm = refMm;
    a.refSpeedMmS = refSpeedMmS;
    a.speedMmS = speedMmS;
    a.startHeadingDeg = startHeadingDeg;
    progressBegin(a.watch, a.targetMm - entryMm);
}

// Begin a running arc farther on: it has barely turned yet.
inline void arcPutOff(Arc &a, float entryMm)
{
    a.targetMm += entryMm - a.startMm;
    a.startMm = entryMm;
}

// The heading follows the odometer, not the speed reference: a lagging robot would turn early.
inline MoveStatus arcStep(Arc &a, const PlanParams &plan, const MotionFeedback &fb, uint16_t dtMs,
                          MotionTarget &out)
{
    const float dtS = static_cast<float>(dtMs) / 1000.0f;
    // The reference keeps its speed into the next move.
    a.refSpeedMmS = profileStep(a.refSpeedMmS, 1e9f, a.speedMmS, plan.accelMmS2, a.speedMmS, dtS,
                                planDecel(plan));
    a.refMm += a.refSpeedMmS * dtS;

    const float length = a.targetMm - a.startMm;
    const bool over = fb.distMm >= a.targetMm;
    float done = length > 0.0f ? (fb.distMm - a.startMm) / length : 1.0f;
    done = done > 1.0f ? 1.0f : (done < 0.0f ? 0.0f : done);
    const float sweepSign = a.sweepDeg >= 0.0f ? 1.0f : -1.0f;

    out.distRefMm = a.refMm;
    out.speedRefMmS = a.refSpeedMmS;
    out.headingRefDeg =
        headingWrapDeg(a.startHeadingDeg + a.sweepDeg * arc_detail::sweepShare(done, a.rampFrac));
    out.yawRateRefDps = (over || done <= 0.0f || done >= 1.0f || length <= 0.0f)
                            ? 0.0f
                            : sweepSign * absf(a.sweepDeg) *
                                  arc_detail::sweepRate(done, a.rampFrac) * a.refSpeedMmS / length;
    out.pivot = false;
    out.rolling = true;
    out.newMove = false; // the reference carries on from the move into the arc
    out.unwindTurn = true;

    if (absf(headingWrapDeg(out.headingRefDeg - fb.headingDeg)) > ARC_STUCK_HEADING_DEG) {
        return MoveStatus::Stuck;
    }
    if (over) {
        return MoveStatus::Done;
    }
    const float err = absf(a.targetMm - fb.distMm);
    if (progressStep(a.watch, err, plan.stepToleranceMm, plan.progressMinMm, plan.patienceMs,
                     dtMs)) {
        return MoveStatus::Stuck;
    }
    return MoveStatus::Running;
}
