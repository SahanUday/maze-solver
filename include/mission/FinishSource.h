// ============================================================================
//  mission/FinishSource.h  --  what tells Section B's exploring it has reached the finish. Pure
//  logic, no hardware, no Arduino.h.
//
//  The mission does not know how a finish is recognised: a caller plugs in a function with its own
//  context pointer (a plain function pointer, no std::function, so it costs nothing on the AVR).
//  It is asked only while the robot is stepping, and only until a stop has been asked for: not on
//  every tick, so a detector must not count on seeing each one. `ctx` is const, so a detector that
//  remembers something keeps that state elsewhere, or casts. The robot's detector is
//  finishOnWhite(): the white run that perception keeps every tick (sense/FloorPattern.h,
//  WhiteRun) has reached a length. missionParams() plugs it in. Without a detector, Section B is
//  explored until nothing reachable is left.
//  docs/architecture/modules/section_b.md
// ============================================================================

#pragma once

#include "sense/Perception.h"
#include "spec/tuning/FloorPattern.h"

struct FinishSource {
    // True while the robot is on the finish tile (or the finish pattern is under the array).
    bool (*told)(const void *ctx, const Perception &pc) = nullptr;
    const void *ctx = nullptr;
};

inline bool finishPlugged(const FinishSource &f)
{
    return f.told != nullptr;
}

inline bool finishTold(const FinishSource &f, const Perception &pc)
{
    return f.told != nullptr && f.told(f.ctx, pc);
}

// The robot's detector: the array has run over white for `minMm` without a break. Only the finish
// tile is that long a white in Section B (the marker's frames are a few cm); where it is placed
// does not matter.
struct FinishOnWhite {
    float minMm = FINISH_WHITE_MIN_MM;
};

inline bool finishOnWhite(const void *ctx, const Perception &pc)
{
    return pc.whiteRunMm >= static_cast<const FinishOnWhite *>(ctx)->minMm;
}

// What missionParams() plugs in.
inline constexpr FinishOnWhite FINISH_ON_WHITE{};

inline FinishSource finishOnWhiteSource(const FinishOnWhite &f = FINISH_ON_WHITE)
{
    FinishSource s;
    s.told = finishOnWhite;
    s.ctx = &f;
    return s;
}
