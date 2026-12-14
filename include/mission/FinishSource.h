// ============================================================================
// mission/FinishSource.h  --  what tells Section B's exploring it has reached the finish. A plain
// function pointer with a context, so it costs nothing on the AVR. It is asked only while
// stepping, so a detector must not count on every tick.
// docs/architecture/modules/section_b.md
// ============================================================================

#pragma once

#include "sense/Perception.h"
#include "spec/tuning/FloorPattern.h"

struct FinishSource {
    // True on the finish.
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

// The robot's detector: `minMm` of unbroken white. Only the finish tile is that long a white in
// Section B.
struct FinishOnWhite {
    float minMm = FINISH_WHITE_MIN_MM;
};

inline bool finishOnWhite(const void *ctx, const Perception &pc)
{
    return pc.whiteRunMm >= static_cast<const FinishOnWhite *>(ctx)->minMm;
}

inline constexpr FinishOnWhite FINISH_ON_WHITE{};

inline FinishSource finishOnWhiteSource(const FinishOnWhite &f = FINISH_ON_WHITE)
{
    FinishSource s;
    s.told = finishOnWhite;
    s.ctx = &f;
    return s;
}
