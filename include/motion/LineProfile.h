// ============================================================================
//  motion/LineProfile.h  --  the line's shape as one run drove it, and the speed a later run can
//  take each part of it at. Pure logic, no hardware, no Arduino.h - testable under env:native.
//
//  A run that follows the line records the heading every LINE_PROFILE_STEP_MM along it, from where
//  the line part began (the odometer and the heading then). A later run, on the same line, looks
//  ahead in that record: each step's turn over its length is how sharp the line is there, and the
//  speed there is capped so the robot turns at no more than LineProfileUse::turnDps; before it the
//  cap rises with the distance left to brake in. So the robot slows for a sharp corner, less for a
//  gentle bend, and runs on along the straights. docs/architecture/modules/line_profile.md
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
    float turnDps = 0.0f;     // the fastest turn the robot keeps the line through; 0 = not used
    float minMmS = 0.0f;      // the cap goes no lower
    float decelMmS2 = 0.0f;   // braking toward a bend
    float aheadMm = 0.0f;     // how far ahead bends are looked for
    float earlyMm = 0.0f;     // ... and taken as this much nearer: the odometer differs run to run
    float straightMmS = 0.0f; // the speed elsewhere, with a record to use; 0 = the line's own
    // Turning into a bend before the array sees it: the record's turn over the next `steerLeadMm`
    // is added to the line's heading reference, at most `steerMaxDeg`. 0 = off.
    float steerLeadMm = 0.0f;
    float steerMaxDeg = 0.0f;
    // A turn of `tightDeg` or more over the next `steerLeadMm` is a corner: the robot is told to
    // turn at the record's rate there, and may slow its inner wheel as far as it needs. 0 = off.
    float tightDeg = 0.0f;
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
    return u.turnDps > 0.0f && p.count >= 2;
}

// The speed allowed `alongMm` into the line: each step ahead held to `turnDps` over its turn, and
// reached braking at `decelMmS2`. `vMaxMmS` where the record shows no bend, or is not used.
inline float lineProfileSpeedCap(const LineProfile &p, const LineProfileUse &u, float alongMm,
                                 float vMaxMmS)
{
    if (!lineProfileUsable(p, u) || alongMm < 0.0f) {
        return vMaxMmS;
    }
    float cap = vMaxMmS;
    // From the step the robot is in to `aheadMm` on.
    for (int16_t i = static_cast<int16_t>(alongMm / LINE_PROFILE_STEP_MM); i + 1 < p.count; ++i) {
        const float at = static_cast<float>(i) * LINE_PROFILE_STEP_MM;
        if (at > alongMm + u.aheadMm) {
            break;
        }
        float turn =
            static_cast<float>(p.heading[i + 1] - p.heading[i]) * LINE_PROFILE_DEG_PER_UNIT;
        turn = turn < 0.0f ? -turn : turn;
        if (turn <= 0.0f) {
            continue;
        }
        float v = u.turnDps * LINE_PROFILE_STEP_MM / turn; // deg/s over deg/mm
        v = v < u.minMmS ? u.minMmS : v;
        const float from = at - u.earlyMm;
        const float left = from > alongMm ? from - alongMm : 0.0f;
        v = sqrtf(v * v + 2.0f * u.decelMmS2 * left);
        cap = v < cap ? v : cap;
    }
    return cap;
}

// The record's heading `alongMm` into the line, between its samples; its ends past them.
inline float lineProfileHeadingAt(const LineProfile &p, float alongMm)
{
    if (p.count == 0) {
        return 0.0f;
    }
    const float x = alongMm < 0.0f ? 0.0f : alongMm / LINE_PROFILE_STEP_MM;
    const uint8_t i = static_cast<uint8_t>(x);
    if (i + 1 >= p.count) {
        return static_cast<float>(p.heading[p.count - 1]) * LINE_PROFILE_DEG_PER_UNIT;
    }
    const float f = x - static_cast<float>(i);
    return (static_cast<float>(p.heading[i]) * (1.0f - f) +
            static_cast<float>(p.heading[i + 1]) * f) *
           LINE_PROFILE_DEG_PER_UNIT;
}

// The record's turn over the next `steerLeadMm`, `alongMm` into the line. 0 when not used.
inline float lineProfileTurnAhead(const LineProfile &p, const LineProfileUse &u, float alongMm)
{
    if (!lineProfileUsable(p, u) || u.steerLeadMm <= 0.0f) {
        return 0.0f;
    }
    return lineProfileHeadingAt(p, alongMm + u.steerLeadMm) - lineProfileHeadingAt(p, alongMm);
}

// The turn to add to the line's heading reference: the turn ahead, at most `steerMaxDeg`.
inline float lineProfileSteerAhead(const LineProfile &p, const LineProfileUse &u, float alongMm)
{
    const float turn = lineProfileTurnAhead(p, u, alongMm);
    return turn > u.steerMaxDeg ? u.steerMaxDeg : (turn < -u.steerMaxDeg ? -u.steerMaxDeg : turn);
}

// In a corner, the turn rate to drive at `speedMmS`: the turn ahead over its length. 0 elsewhere.
inline float lineProfileCornerRate(const LineProfile &p, const LineProfileUse &u, float alongMm,
                                   float speedMmS)
{
    const float turn = lineProfileTurnAhead(p, u, alongMm);
    const bool corner = u.tightDeg > 0.0f && (turn >= u.tightDeg || turn <= -u.tightDeg);
    return corner ? speedMmS * turn / u.steerLeadMm : 0.0f;
}
