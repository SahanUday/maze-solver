// ============================================================================
//  motion/LineProfile.h  --  the line's shape as one run drove it, and the speed a later run can
//  take each part of it at. Pure logic, no hardware, no Arduino.h - testable under env:native.
//
//  A run that follows the line records the heading every LINE_PROFILE_STEP_MM along it, from where
//  the line part began (the odometer and the heading then). A later run, on the same line, looks
//  ahead in that record: where the heading turns by LineProfileUse::bendDeg or more within
//  `windowMm`, the line bends, and the speed there is capped at `bendMmS`; before it the cap rises
//  with the distance left to brake in. So the robot slows before a bend it would otherwise lose the
//  line in, and runs on between them. docs/architecture/modules/line_profile.md
// ============================================================================

#pragma once

#include <math.h>
#include <stdint.h>

#include "motion/Heading.h"

constexpr uint16_t LINE_PROFILE_STEP_MM = 60;
constexpr uint8_t LINE_PROFILE_MAX = 72;          // 4.3 m of line
constexpr float LINE_PROFILE_DEG_PER_UNIT = 2.0f; // a sample's heading, in 2 degree steps

// The heading every LINE_PROFILE_STEP_MM from the line's start, relative to the heading there.
struct LineProfile {
    uint8_t count = 0;
    int8_t heading[LINE_PROFILE_MAX] = {};
};

// Recording one.
struct LineProfileRec {
    bool on = false;
    float startMm = 0.0f;
    float startHeadingDeg = 0.0f;
    LineProfile profile;
};

// How a run uses one.
struct LineProfileUse {
    float bendDeg =
        0.0f; // a turn this sharp within `windowMm` is a bend; 0 = the record is not used
    float windowMm = 0.0f;    // ... rounded down to whole samples, at least one
    float bendMmS = 0.0f;     // the speed in a bend
    float decelMmS2 = 0.0f;   // braking toward it
    float aheadMm = 0.0f;     // how far ahead bends are looked for
    float earlyMm = 0.0f;     // ... and taken as this much nearer: the odometer differs run to run
    float straightMmS = 0.0f; // the speed between bends, with a record to use; 0 = the line's own
};

inline void lineProfileRecBegin(LineProfileRec &r, float distMm, float headingDeg)
{
    r.on = true;
    r.startMm = distMm;
    r.startHeadingDeg = headingDeg;
    r.profile.count = 0;
}

// One tick: a sample for every step passed since the last.
inline void lineProfileRecPut(LineProfileRec &r, float distMm, float headingDeg)
{
    if (!r.on) {
        return;
    }
    LineProfile &p = r.profile;
    while (p.count < LINE_PROFILE_MAX &&
           distMm - r.startMm >= static_cast<float>(p.count) * LINE_PROFILE_STEP_MM) {
        const float rel =
            headingWrapDeg(headingDeg - r.startHeadingDeg) / LINE_PROFILE_DEG_PER_UNIT;
        const float clamped = rel > 127.0f ? 127.0f : (rel < -127.0f ? -127.0f : rel);
        p.heading[p.count] = static_cast<int8_t>(lroundf(clamped));
        ++p.count;
    }
}

// A record to slow for bends by.
inline bool lineProfileUsable(const LineProfile &p, const LineProfileUse &u)
{
    return u.bendDeg > 0.0f && p.count >= 2;
}

// The speed allowed `alongMm` into the line: the bends ahead, each capped at `bendMmS` and reached
// braking at `decelMmS2`. `vMaxMmS` where the record shows none, or the record is not used.
inline float lineProfileSpeedCap(const LineProfile &p, const LineProfileUse &u, float alongMm,
                                 float vMaxMmS)
{
    if (!lineProfileUsable(p, u) || alongMm < 0.0f) {
        return vMaxMmS;
    }
    uint8_t span = static_cast<uint8_t>(u.windowMm / LINE_PROFILE_STEP_MM);
    span = span < 1 ? 1 : span;
    float cap = vMaxMmS;
    // From the sample at or before the robot (it may be in a bend already) to `aheadMm` on.
    const int16_t first = static_cast<int16_t>(alongMm / LINE_PROFILE_STEP_MM);
    for (int16_t i = first; i + span < p.count; ++i) {
        const float at = static_cast<float>(i) * LINE_PROFILE_STEP_MM;
        if (at > alongMm + u.aheadMm) {
            break;
        }
        const float turn = headingWrapDeg(static_cast<float>(p.heading[i + span] - p.heading[i]) *
                                          LINE_PROFILE_DEG_PER_UNIT);
        if (turn < u.bendDeg && turn > -u.bendDeg) {
            continue;
        }
        const float from = at - u.earlyMm;
        const float left = from > alongMm ? from - alongMm : 0.0f;
        const float v = sqrtf(u.bendMmS * u.bendMmS + 2.0f * u.decelMmS2 * left);
        cap = v < cap ? v : cap;
    }
    return cap;
}
