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

#include "core/MathUtil.h"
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
    uint8_t keptCount = 0; // samples in the record this one is made over; 0 = none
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
    // A corner of `planDeg` or more within two steps is driven as one planned arc (`planRadiusMm`,
    // at `planSpeedMmS`), begun when the array tells it: the line runs off to the corner's side by
    // `planTriggerErrMm`, or is gone. The robot is down to the arc's speed `planBeforeMm` before
    // the corner, and waits for the array from there to `planAfterMm` past it. 0 = off.
    float planDeg = 0.0f;
    float planMaxDeg = 0.0f; // ... and no more than this in all (0 = no limit)
    float planRadiusMm = 0.0f;
    float planSpeedMmS = 0.0f;
    float planBeforeMm = 0.0f;
    float planAfterMm = 0.0f;
    float planTriggerErrMm = 0.0f;
    float planBrakeMm = 0.0f; // down to the arc's speed this far before it (0 = `planBeforeMm`)
    float planRampFrac = 0.0f;
};

// A sharp corner in the record: where its heading is halfway round, and how far it turns.
struct LineCorner {
    float atMm = 0.0f;
    float turnDeg = 0.0f;
};

constexpr float LINE_CORNER_STEP_DEG = 8.0f; // a step turning this much is part of a corner

inline void lineProfileRecBegin(LineProfileRec &r, float distMm, float headingDeg)
{
    r.on = true;
    r.startMm = distMm;
    r.startHeadingDeg = headingDeg;
    r.keptCount = r.profile.count;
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
        // On from the sample before, not wrapped: past 180 degrees from the start, a wrapped
        // heading would read as a turn the other way round.
        const float before =
            p.count == 0 ? 0.0f
                         : static_cast<float>(p.heading[p.count - 1]) * LINE_PROFILE_DEG_PER_UNIT;
        const float rel = (before + headingWrapDeg(headingDeg - r.startHeadingDeg - before)) /
                          LINE_PROFILE_DEG_PER_UNIT;
        p.heading[p.count] = static_cast<int8_t>(lroundf(clampSymmetric(rel, 127.0f)));
        ++p.count;
    }
}

constexpr uint8_t LINE_PROFILE_SLACK = 2; // samples two runs of one line may differ by

// Whether a record may take the place of the one it was made over: not one much longer, the run
// having wandered or lost the line. Losing it to search in place adds no length.
inline bool lineProfileReplaces(const LineProfileRec &r)
{
    return r.keptCount == 0 || r.profile.count <= r.keptCount + LINE_PROFILE_SLACK;
}

// A record to slow for bends by.
inline bool lineProfileUsable(const LineProfile &p, const LineProfileUse &u)
{
    return u.turnDps > 0.0f && p.count >= 2;
}

// How far into the line the record goes.
inline float lineProfileLengthMm(const LineProfile &p)
{
    return static_cast<float>(p.count) * LINE_PROFILE_STEP_MM;
}

namespace line_profile_detail
{

inline int16_t stepTurn(const LineProfile &p, int16_t i)
{
    return static_cast<int16_t>(p.heading[i + 1] - p.heading[i]);
}

inline bool steep(int16_t turnUnits)
{
    const float deg =
        static_cast<float>(turnUnits < 0 ? -turnUnits : turnUnits) * LINE_PROFILE_DEG_PER_UNIT;
    return deg >= LINE_CORNER_STEP_DEG;
}

} // namespace line_profile_detail

// The first sharp corner (LineProfileUse::planDeg) whose window, `planAfterMm` past it, is not yet
// behind `alongMm`. Its steps are the run of steep ones turning the same way; it is at the point
// its heading is halfway between the one before and the one after. One of more than `planMaxDeg`
// in all is not one: the arc would begin too late for it.
inline bool lineProfileCornerAhead(const LineProfile &p, const LineProfileUse &u, float alongMm,
                                   LineCorner &c)
{
    using namespace line_profile_detail;
    if (!lineProfileUsable(p, u) || u.planDeg <= 0.0f) {
        return false;
    }
    for (int16_t i = 0; i + 2 < p.count; ++i) {
        const int16_t two = static_cast<int16_t>(p.heading[i + 2] - p.heading[i]);
        if (static_cast<float>(two < 0 ? -two : two) * LINE_PROFILE_DEG_PER_UNIT < u.planDeg) {
            continue;
        }
        int16_t a = i;
        while (a + 1 < p.count && !steep(stepTurn(p, a))) {
            ++a;
        }
        const bool right = stepTurn(p, a) < 0;
        int16_t b = a;
        while (b + 1 < p.count && steep(stepTurn(p, b)) && (stepTurn(p, b) < 0) == right) {
            ++b;
        }
        const float before = static_cast<float>(p.heading[a]) * LINE_PROFILE_DEG_PER_UNIT;
        const float after = static_cast<float>(p.heading[b]) * LINE_PROFILE_DEG_PER_UNIT;
        const float mid = 0.5f * (before + after);
        float at = static_cast<float>(a) * LINE_PROFILE_STEP_MM;
        for (int16_t k = a; k < b; ++k) {
            const float h0 = static_cast<float>(p.heading[k]) * LINE_PROFILE_DEG_PER_UNIT;
            const float h1 = static_cast<float>(p.heading[k + 1]) * LINE_PROFILE_DEG_PER_UNIT;
            if ((h0 - mid) * (h1 - mid) <= 0.0f && h1 != h0) {
                at = (static_cast<float>(k) + (mid - h0) / (h1 - h0)) * LINE_PROFILE_STEP_MM;
                break;
            }
        }
        const bool tooSharp = u.planMaxDeg > 0.0f && absf(after - before) > u.planMaxDeg;
        if (!tooSharp && at + u.planAfterMm >= alongMm) {
            c.atMm = at;
            c.turnDeg = after - before;
            return true;
        }
        i = b; // past this one
    }
    return false;
}

// Within a planned corner's window: from `planBeforeMm` before it to `planAfterMm` past it.
inline bool lineProfileInPlanned(const LineCorner &c, const LineProfileUse &u, float alongMm)
{
    return alongMm >= c.atMm - u.planBeforeMm && alongMm <= c.atMm + u.planAfterMm;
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
    LineCorner corner;
    const bool planned = lineProfileCornerAhead(p, u, alongMm, corner);
    if (planned) {
        // Down to the arc's speed by `planBrakeMm` before it; the arc then holds its own.
        const float from = corner.atMm - (u.planBrakeMm > 0.0f ? u.planBrakeMm : u.planBeforeMm);
        const float left = from > alongMm ? from - alongMm : 0.0f;
        const float v = sqrtf(u.planSpeedMmS * u.planSpeedMmS + 2.0f * u.decelMmS2 * left);
        cap = v < cap ? v : cap;
    }
    // From the step the robot is in to `aheadMm` on.
    for (int16_t i = static_cast<int16_t>(alongMm / LINE_PROFILE_STEP_MM); i + 1 < p.count; ++i) {
        const float at = static_cast<float>(i) * LINE_PROFILE_STEP_MM;
        if (at > alongMm + u.aheadMm) {
            break;
        }
        if (planned && lineProfileInPlanned(corner, u, at + 0.5f * LINE_PROFILE_STEP_MM)) {
            continue; // the planned corner's own
        }
        const float turn = absf(static_cast<float>(line_profile_detail::stepTurn(p, i)) *
                                LINE_PROFILE_DEG_PER_UNIT);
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
    return clampSymmetric(turn, u.steerMaxDeg);
}

// In a corner, the turn rate to drive at `speedMmS`: the turn ahead over its length. 0 elsewhere.
inline float lineProfileCornerRate(const LineProfile &p, const LineProfileUse &u, float alongMm,
                                   float speedMmS)
{
    const float turn = lineProfileTurnAhead(p, u, alongMm);
    const bool corner = u.tightDeg > 0.0f && absf(turn) >= u.tightDeg;
    return corner ? speedMmS * turn / u.steerLeadMm : 0.0f;
}
