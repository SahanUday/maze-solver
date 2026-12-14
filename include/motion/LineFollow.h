// ============================================================================
//  motion/LineFollow.h  --  following the black line on the white bridge tiles. No hardware, no
//  Arduino.h - testable under env:native.
//
//  The line view (LineView.h) says where the line is; this steers on it: the line error becomes a
//  heading offset from the CURRENT heading, so bends are followed. A line that is lost is searched
//  for by turning toward the side it was last seen on. The line is over either on white floor (it
//  has been gone that far) or where the board ends onto Section B's black maze floor (OnFloor).
//  docs/architecture/modules/line_follow.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "core/MathUtil.h"
#include "motion/Heading.h"
#include "sense/FloorPattern.h"
#include "sense/LineView.h"
#include "motion/MotionProfile.h"
#include "motion/MotionTypes.h"

struct LineParams {
    float kp = 0.0f; // deg of heading offset per mm of line error
    float kd = 0.0f; // ... per mm/s of error rate
    float steerMaxDeg = 0.0f;
    float speedMmS = 0.0f;
    float accelMmS2 = 0.0f;
    float slowdownErrMm = 0.0f; // error at which the speed has dropped to slowdownPct; 0 = never
    uint8_t slowdownPct = 100;
    // Hold the speed with the distance loop: the reference advances at the reference speed, at most
    // holdLagMm from the robot. false = feedforward alone.
    bool holdSpeed = false;
    float holdLagMm = 30.0f;
    float slowdownFromMm = 0.0f; // no slowing for an error up to this
    // A line this far off is a sharp corner: one wheel may reverse to turn. 0 = never.
    float cornerErrMm = 0.0f;
    float searchRateDps = 0.0f;  // spin rate while the line is lost; 0 = straight on
    float searchSpeedMmS = 0.0f; // forward speed while it searches; 0 = stop and turn on the spot
    uint16_t lostTimeoutMs = 0;  // searched this long without finding it: Lost; 0 = for ever
    // The line is over when it has been gone (white floor, no line) for this far after it was
    // seen. The robot keeps rolling at searchSpeedMmS while it checks, so the distance adds up.
    // 0 = never.
    float endLostMm = 0.0f;
    // A bump at the foot of a slope can hold the robot: asked to roll but under `stuckSpeedMmS` for
    // `stuckMs`, extra duty builds up to `boostMaxDuty`, and is taken away once it moves. Both at
    // `boostDutyPerS`. boostMaxDuty 0 = never.
    float stuckSpeedMmS = 0.0f;
    uint16_t stuckMs = 0;
    float boostMaxDuty = 0.0f;
    float boostDutyPerS = 0.0f;
    // Above this nose-up slope (accel counts, Tilt.h) the array may be lifted off the floor, and an
    // all-white view is not a lost line (off the board it is still the floor's end, below); 0 =
    // never.
    int16_t rampInclineCounts = 0;
    // The board ends onto Section B's black maze floor (ADR 0037). After the line has been seen,
    // black (air too, airAsBlack) for `floorBlackMm` puts the robot off the board, unless the line
    // comes back.
    // Off the board, the next white (the marker's frame) or black running on to `floorLongMm` is
    // the floor: OnFloor. 0 = never. A break in the black shorter than `floorGlitchMm` is bridged.
    float floorBlackMm = 0.0f;
    float floorLongMm = 0.0f;
    float floorGlitchMm = 0.0f;
    // The line's first stretch (lineFollowStartZone): it is neither over nor searched for there,
    // and out of view the robot holds the heading it left by. 0 = none.
    float startZoneMm = 0.0f;
};

enum class LineStatus : uint8_t {
    Following,
    Searching, // line lost, turning toward the side it was last seen on
    Ended,     // gone for endLostMm and the robot has stopped
    Lost,      // searched for lostTimeoutMs without finding it
    OnFloor,   // off the board onto the maze floor, still rolling on along the last heading
};

struct LineFollow {
    enum class Mode : uint8_t { Follow, Search, Ended, Lost, OnFloor };
    Mode mode = Mode::Follow;
    float refSpeedMmS = 0.0f;
    float refDistMm = 0.0f;  // the reference position of a held speed (LineParams::holdSpeed)
    bool wasRolling = false; // a held speed was asked for
    uint16_t stuckForMs = 0;
    float boostDuty = 0.0f;
    float holdHeadingDeg = 0.0f; // last heading with the line in view
    float filtErrMm = 0.0f;
    bool haveErr = false;
    float side = 1.0f; // +1 line last seen left, -1 right
    bool sawLine = false;
    float lostRunMm = 0.0f; // travelled over white floor since the line was last seen
    float lastDistMm = 0.0f;
    uint16_t lostMs = 0;
    // Black floor under the array since the line was last seen (FloorPattern.h). `offBoard` once it
    // reached floorBlackMm, with the axle's odometer where it began: the array was then over the
    // board's end.
    FloorRun floorRun;
    float floorRunMm = 0.0f;
    float floorFromMm = 0.0f;
    bool offBoard = false;
    bool startZone = false; // the line's start: where it began, and the heading left by
    float startMm = 0.0f;
    float startHeadingDeg = 0.0f;
    bool fresh = true;
};

constexpr float LINE_ERR_FILTER = 0.5f;
constexpr float LINE_SEARCH_LEAD_DEG = 30.0f; // how far ahead of the robot the search aims
constexpr float LINE_STOPPED_MM_S = 10.0f;    // below this the robot counts as stopped

// `alreadyOnLine`: the line is under the array, so losing it later can mean its end.
inline void lineFollowBegin(LineFollow &lf, const MotionFeedback &fb, bool alreadyOnLine)
{
    lf = LineFollow{};
    lf.refSpeedMmS = fb.speedMmS;
    lf.refDistMm = fb.distMm;
    lf.holdHeadingDeg = fb.headingDeg;
    lf.lastDistMm = fb.distMm;
    lf.sawLine = alreadyOnLine;
}

// This follow is the line's start, left along `headingDeg` (LineParams::startZoneMm). A later
// lineFollowBegin has none.
inline void lineFollowStartZone(LineFollow &lf, const MotionFeedback &fb, float headingDeg)
{
    lf.startZone = true;
    lf.startMm = fb.distMm;
    lf.startHeadingDeg = headingDeg;
}

namespace line_follow_detail
{

// Black floor under the array since the line, counted from where it began; the line or white ends
// it. Air counts as black: Section B's floor reads as high as air (airAsBlack). The slope is not
// asked: the ramp up into Section B ends on the entry tile, so the robot is still nose-up when the
// array reaches the floor.
inline void floorRun(LineFollow &lf, const LineParams &p, FloorClass floor, float distMm)
{
    lf.floorRunMm = lf.sawLine ? floorRunStep(lf.floorRun, FloorClass::Black, airAsBlack(floor),
                                              distMm, p.floorGlitchMm)
                               : 0.0f;
    if (lf.floorRunMm <= 0.0f) {
        lf.offBoard = false;
    } else if (!lf.offBoard && lf.floorRunMm >= p.floorBlackMm) {
        lf.offBoard = true;
        lf.floorFromMm = lf.floorRun.startMm;
    }
}

// Extra duty while the robot is held up.
inline void boostWhenStuck(LineFollow &lf, const LineParams &p, const MotionFeedback &fb,
                           uint16_t dtMs, MotionTarget &out)
{
    const bool asked = out.speedRefMmS > p.stuckSpeedMmS;
    const bool stuck = p.boostMaxDuty > 0.0f && asked && fb.speedMmS < p.stuckSpeedMmS;
    const float step = p.boostDutyPerS * static_cast<float>(dtMs) / 1000.0f;
    lf.stuckForMs = stuck ? static_cast<uint16_t>(lf.stuckForMs + dtMs) : 0;
    lf.stuckForMs = lf.stuckForMs > p.stuckMs ? p.stuckMs : lf.stuckForMs;
    if (!asked) {
        lf.boostDuty = 0.0f;
    } else if (stuck && lf.stuckForMs >= p.stuckMs) {
        lf.boostDuty = lf.boostDuty + step > p.boostMaxDuty ? p.boostMaxDuty : lf.boostDuty + step;
    } else if (!stuck) {
        lf.boostDuty = lf.boostDuty > step ? lf.boostDuty - step : 0.0f;
    }
    out.boostDuty = lf.boostDuty;
}

} // namespace line_follow_detail

// One tick. `floor` tells black floor from air (sense/FloorPattern.h).
inline LineStatus lineFollowStep(LineFollow &lf, const LineParams &p, const MotionFeedback &fb,
                                 const LineView &lv, FloorClass floor, int16_t inclineCounts,
                                 uint16_t dtMs, MotionTarget &out)
{
    const float dtS = static_cast<float>(dtMs) / 1000.0f;
    const bool onRamp = p.rampInclineCounts > 0 && inclineCounts > p.rampInclineCounts;
    const float travelled = fb.distMm - lf.lastDistMm;
    lf.lastDistMm = fb.distMm;

    if (lf.mode == LineFollow::Mode::Follow || lf.mode == LineFollow::Mode::Search) {
        const bool atStart = lf.startZone && fb.distMm - lf.startMm < p.startZoneMm;
        const bool floorEnd = p.floorBlackMm > 0.0f && !atStart;
        if (atStart && !lv.onLine) {
            lf.holdHeadingDeg = lf.startHeadingDeg;
        }
        if (floorEnd) {
            line_follow_detail::floorRun(lf, p, floor, fb.distMm);
        }
        if (lv.onLine) {
            lf.mode = LineFollow::Mode::Follow;
            lf.sawLine = true;
            lf.lostRunMm = 0.0f;
            lf.lostMs = 0;
        } else if (floorEnd && lf.offBoard && lv.allWhite) {
            lf.mode = LineFollow::Mode::OnFloor; // the marker's frame, past the floor's edge
        } else if (lv.allBlack || !lv.valid) {
            // Black under the whole array: a lifted array at the ramp's crest, or bare dark floor.
            // Neither is "the line is gone": carry on along the last heading.
            lf.mode = LineFollow::Mode::Follow;
            lf.lostRunMm = 0.0f;
            lf.lostMs = 0;
            if (floorEnd && p.floorLongMm > 0.0f && lf.floorRunMm >= p.floorLongMm) {
                lf.mode = LineFollow::Mode::OnFloor;
            }
        } else if (lv.allWhite && !onRamp && !atStart) {
            lf.mode = LineFollow::Mode::Search;
            lf.lostRunMm += travelled > 0.0f ? travelled : 0.0f;
            lf.lostMs = static_cast<uint16_t>(lf.lostMs + dtMs);
            if (lf.sawLine && p.endLostMm > 0.0f && lf.lostRunMm >= p.endLostMm) {
                lf.mode = LineFollow::Mode::Ended;
            } else if (p.lostTimeoutMs > 0 && lf.lostMs >= p.lostTimeoutMs) {
                lf.mode = LineFollow::Mode::Lost;
            }
        }
    }

    out = MotionTarget{};
    out.distRefMm = fb.distMm; // speed-controlled: no position to chase
    if (lf.mode != LineFollow::Mode::Follow) {
        lf.refDistMm = fb.distMm; // a held speed starts again from the robot
    }
    out.newMove = lf.fresh;
    lf.fresh = false;

    switch (lf.mode) {
        case LineFollow::Mode::Follow: {
            float speed = p.speedMmS;
            float trim = 0.0f;
            if (lv.onLine) {
                const float prev = lf.haveErr ? lf.filtErrMm : lv.errMm;
                lf.filtErrMm = prev + LINE_ERR_FILTER * (lv.errMm - prev);
                lf.haveErr = true;
                const float rate =
                    dtMs > 0 ? (lf.filtErrMm - prev) * 1000.0f / static_cast<float>(dtMs) : 0.0f;
                trim = p.kp * lf.filtErrMm + p.kd * rate;
                trim = trim > p.steerMaxDeg ? p.steerMaxDeg
                                            : (trim < -p.steerMaxDeg ? -p.steerMaxDeg : trim);
                if (lv.errMm > 0.5f || lv.errMm < -0.5f) {
                    lf.side = lv.errMm > 0.0f ? 1.0f : -1.0f;
                }
                if (p.slowdownErrMm > 0.0f) {
                    float frac =
                        (absf(lv.errMm) - p.slowdownFromMm) / (p.slowdownErrMm - p.slowdownFromMm);
                    frac = frac > 1.0f ? 1.0f : (frac < 0.0f ? 0.0f : frac);
                    speed *= 1.0f - frac * (1.0f - static_cast<float>(p.slowdownPct) / 100.0f);
                }
                lf.holdHeadingDeg = fb.headingDeg;
            } else {
                lf.haveErr = false; // no line in view: carry on along the last good heading
            }
            lf.refSpeedMmS = profileStep(lf.refSpeedMmS, 1e9f, speed, p.accelMmS2, speed, dtS);
            out.speedRefMmS = lf.refSpeedMmS;
            if (p.holdSpeed) {
                float lead = lf.refDistMm + lf.refSpeedMmS * dtS - fb.distMm;
                lead =
                    lead > p.holdLagMm ? p.holdLagMm : (lead < -p.holdLagMm ? -p.holdLagMm : lead);
                lf.refDistMm = fb.distMm + lead;
                out.distRefMm = lf.refDistMm;
                lf.wasRolling = out.speedRefMmS > 0.0f;
            }
            out.headingRefDeg =
                headingWrapDeg((lv.onLine ? fb.headingDeg : lf.holdHeadingDeg) + trim);
            line_follow_detail::boostWhenStuck(lf, p, fb, dtMs, out);
            out.unwindTurn = true;
            out.forwardOnly = p.cornerErrMm <= 0.0f || absf(lf.filtErrMm) < p.cornerErrMm;
            return LineStatus::Following;
        }
        case LineFollow::Mode::Search:
            // Roll on at the search speed. With a search rate, turn toward where the line was last
            // seen; without one, go straight on along the last heading.
            lf.refSpeedMmS = p.searchSpeedMmS > 0.0f
                                 ? profileStep(lf.refSpeedMmS, 1e9f, p.searchSpeedMmS, p.accelMmS2,
                                               p.searchSpeedMmS, dtS)
                                 : 0.0f;
            out.speedRefMmS = lf.refSpeedMmS;
            if (p.searchRateDps > 0.0f) {
                out.headingRefDeg = headingWrapDeg(fb.headingDeg + lf.side * LINE_SEARCH_LEAD_DEG);
                out.yawRateRefDps = lf.side * p.searchRateDps;
            } else {
                out.headingRefDeg = headingWrapDeg(lf.holdHeadingDeg);
            }
            // Stopped to turn: drop once what the distance loop wound up while the speed was held,
            // so it does not drive the standing robot.
            if (lf.wasRolling && out.speedRefMmS <= 0.0f) {
                out.newMove = true;
                lf.wasRolling = false;
            }
            return LineStatus::Searching;

        case LineFollow::Mode::Ended:
            // The line is over: brake to a stop along the last heading.
            lf.refSpeedMmS = profileStep(lf.refSpeedMmS, 1e9f, 0.0f, p.accelMmS2, 0.0f, dtS);
            out.speedRefMmS = lf.refSpeedMmS;
            out.headingRefDeg = headingWrapDeg(lf.holdHeadingDeg);
            if (lf.refSpeedMmS == 0.0f && fb.speedMmS < LINE_STOPPED_MM_S &&
                fb.speedMmS > -LINE_STOPPED_MM_S) {
                return LineStatus::Ended;
            }
            return LineStatus::Searching;

        case LineFollow::Mode::OnFloor:
            // Off the board: roll on along the last heading; the mission takes over.
            lf.refSpeedMmS =
                profileStep(lf.refSpeedMmS, 1e9f, p.speedMmS, p.accelMmS2, p.speedMmS, dtS);
            out.speedRefMmS = lf.refSpeedMmS;
            out.headingRefDeg = headingWrapDeg(lf.holdHeadingDeg);
            return LineStatus::OnFloor;

        case LineFollow::Mode::Lost:
            break;
    }
    out.headingRefDeg = fb.headingDeg; // lost: do nothing; the mission decides
    return LineStatus::Lost;
}
