// ============================================================================
// sense/FloorPattern.h  --  what the IR array sees along the path. No hardware, no Arduino.h.
//
// The marker is white-black-white (measured: ~36, ~118, ~37 mm), the gap before the ramp reads
// the top of the ADC scale, the finish is a long white (~215 mm).
//   classifyFloor()   one sweep -> Black / White / Air / Mixed
//   FloorPattern      runs of those -> Marker, Gap
//   FloorRun          how long one class has lasted -> the finish, the line's end
// docs/architecture/modules/floor_pattern.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "sense/LineView.h"
#include "spec/fixed/Hardware.h"

enum class FloorClass : uint8_t {
    Black, // bare maze floor (or a marker's black box)
    White, // every usable channel white
    Air,   // nothing under the array: a gap, or the array lifted clear of the floor
    Mixed, // an edge or the line: part black, part white
};

// Air: at least `airChannels` channels read `airCounts` or more. Black floor reads ~1000 and tape
// ~1020 on a few channels, so it takes most of the array. airCounts == 0 turns Air off.
inline FloorClass classifyFloor(const LineView &v, const uint16_t (&raw)[IR_CHANNEL_COUNT],
                                uint16_t airCounts, uint8_t airChannels)
{
    if (airCounts > 0) {
        uint8_t high = 0;
        for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
            if (raw[ch] >= airCounts) {
                ++high;
            }
        }
        if (high >= airChannels) {
            return FloorClass::Air;
        }
    }
    if (v.allBlack) {
        return FloorClass::Black;
    }
    if (v.allWhite) {
        return FloorClass::White;
    }
    return FloorClass::Mixed;
}

// Section B's floor reads 1019-1023, as high as air: where no gap can be, air is the darkest
// floor (ADR 0037).
constexpr FloorClass airAsBlack(FloorClass c)
{
    return c == FloorClass::Air ? FloorClass::Black : c;
}

enum class PatternEvent : uint8_t {
    None,
    Marker, // white, black, white of the marker's proportions; centreMm is the middle of the black
    Gap,    // air for at least gapMinMm
};

struct PatternParams {
    float frameMinMm = 0.0f; // each white frame of the marker
    // Report the far frame once this long (0 = frameMinMm): a robot stopping on the marker's centre
    // has the array only 25-30 mm into it.
    float farFrameMinMm = 0.0f;
    float frameMaxMm = 0.0f;
    float centreMinMm = 0.0f; // the black box between them
    float centreMaxMm = 0.0f;
    float gapMinMm = 0.0f;
    float glitchMm = 4.0f; // a change shorter than this is noise, not a new run
};

struct PatternRun {
    FloorClass cls = FloorClass::Black;
    float startMm = 0.0f;
    float endMm = 0.0f;
};

struct FloorPattern {
    PatternRun done[3];
    uint8_t doneCount = 0;
    FloorClass cls = FloorClass::Black; // the accepted class of the run in progress
    float runStartMm = 0.0f;
    bool started = false;
    FloorClass pending = FloorClass::Black;
    float pendingStartMm = 0.0f;
    bool havePending = false;
    bool markerSent = false; // for the run in progress
    bool gapSent = false;
};

inline void floorPatternReset(FloorPattern &f)
{
    f = FloorPattern{};
}

namespace pattern_detail
{

inline void pushDone(FloorPattern &f, FloorClass cls, float startMm, float endMm)
{
    f.done[0] = f.done[1];
    f.done[1] = f.done[2];
    f.done[2].cls = cls;
    f.done[2].startMm = startMm;
    f.done[2].endMm = endMm;
    if (f.doneCount < 3) {
        ++f.doneCount;
    }
}

inline bool within(float v, float lo, float hi)
{
    return v >= lo && v <= hi;
}

} // namespace pattern_detail

// Feed one sweep. Mixed never changes the run in progress. On a Marker, `centreMm` is the
// middle of the black box.
inline PatternEvent floorPatternStep(FloorPattern &f, FloorClass seen, float distMm,
                                     const PatternParams &p, float &centreMm)
{
    using namespace pattern_detail;
    if (!f.started) {
        if (seen == FloorClass::Mixed) {
            return PatternEvent::None;
        }
        f.started = true;
        f.cls = seen;
        f.runStartMm = distMm;
        return PatternEvent::None;
    }

    if (seen != FloorClass::Mixed && seen != f.cls) {
        if (!f.havePending || f.pending != seen) {
            f.pending = seen;
            f.pendingStartMm = distMm;
            f.havePending = true;
        }
        if (distMm - f.pendingStartMm >= p.glitchMm) {
            pushDone(f, f.cls, f.runStartMm, f.pendingStartMm);
            f.cls = f.pending;
            f.runStartMm = f.pendingStartMm;
            f.havePending = false;
            f.markerSent = false;
            f.gapSent = false;
        }
    } else if (seen == f.cls) {
        f.havePending = false; // a glitch that went back
    }

    const float length = distMm - f.runStartMm;

    if (f.cls == FloorClass::Air && !f.gapSent && length >= p.gapMinMm) {
        f.gapSent = true;
        return PatternEvent::Gap;
    }

    const float farMin = p.farFrameMinMm > 0.0f ? p.farFrameMinMm : p.frameMinMm;
    if (f.cls == FloorClass::White && !f.markerSent && f.doneCount >= 2 && length >= farMin &&
        length <= p.frameMaxMm) {
        const PatternRun &black = f.done[2];
        const PatternRun &near = f.done[1];
        if (black.cls == FloorClass::Black && near.cls == FloorClass::White &&
            within(black.endMm - black.startMm, p.centreMinMm, p.centreMaxMm) &&
            within(near.endMm - near.startMm, p.frameMinMm, p.frameMaxMm)) {
            f.markerSent = true;
            centreMm = (black.startMm + black.endMm) * 0.5f;
            return PatternEvent::Marker;
        }
    }
    return PatternEvent::None;
}

// The marker is under the array: near frame and box complete, far frame begun, however short.
// For a robot stopped a little short of the tile's centre.
inline bool floorPatternMarkerPending(const FloorPattern &f, const PatternParams &p, float distMm,
                                      float &centreMm)
{
    using namespace pattern_detail;
    if (!f.started || f.markerSent || f.cls != FloorClass::White || f.doneCount < 2) {
        return false;
    }
    const float length = distMm - f.runStartMm;
    if (length < p.glitchMm || length > p.frameMaxMm) {
        return false;
    }
    const PatternRun &black = f.done[2];
    const PatternRun &near = f.done[1];
    if (black.cls == FloorClass::Black && near.cls == FloorClass::White &&
        within(black.endMm - black.startMm, p.centreMinMm, p.centreMaxMm) &&
        within(near.endMm - near.startMm, p.frameMinMm, p.frameMaxMm)) {
        centreMm = (black.startMm + black.endMm) * 0.5f;
        return true;
    }
    return false;
}

// The marker is being crossed and not yet told; `tellByMm` is where on the array's line it is
// told at the latest.
inline bool floorPatternMarkerUnderWay(const FloorPattern &f, const PatternParams &p,
                                       float &tellByMm)
{
    using namespace pattern_detail;
    if (!f.started || f.markerSent || f.doneCount < 1) {
        return false;
    }
    const float farMin = p.farFrameMinMm > 0.0f ? p.farFrameMinMm : p.frameMinMm;
    const float told = farMin + p.glitchMm;
    const auto isFrame = [&p](const PatternRun &r) {
        return r.cls == FloorClass::White &&
               within(r.endMm - r.startMm, p.frameMinMm, p.frameMaxMm);
    };
    if (f.cls == FloorClass::Black && isFrame(f.done[2])) {
        tellByMm = f.runStartMm + p.centreMaxMm + told;
        return true;
    }
    const PatternRun &black = f.done[2];
    if (f.cls == FloorClass::White && f.doneCount >= 2 && black.cls == FloorClass::Black &&
        within(black.endMm - black.startMm, p.centreMinMm, p.centreMaxMm) && isFrame(f.done[1])) {
        tellByMm = black.endMm + told;
        return true;
    }
    return false;
}

// How far the array has run over one class. A break shorter than `glitchMm` is bridged; backing
// up past the start ends it. A turn in place adds nothing.
struct FloorRun {
    bool on = false;
    float startMm = 0.0f;  // where the run began
    bool breaking = false; // a sweep of another class, since breakStartMm
    float breakStartMm = 0.0f;
};

inline float floorRunStep(FloorRun &r, FloorClass want, FloorClass seen, float distMm,
                          float glitchMm)
{
    if (seen == want) {
        if (!r.on) {
            r.on = true;
            r.startMm = distMm;
        }
        r.breaking = false;
    } else if (r.on) {
        if (!r.breaking) {
            r.breaking = true;
            r.breakStartMm = distMm;
        }
        const float broken = distMm - r.breakStartMm;
        if (broken >= glitchMm || -broken >= glitchMm) {
            r.on = false;
            r.breaking = false;
        }
    }
    if (!r.on) {
        return 0.0f;
    }
    // A break counts only once the class is back.
    const float length = (r.breaking ? r.breakStartMm : distMm) - r.startMm;
    if (length < 0.0f) {
        r.on = false;
        r.breaking = false;
        return 0.0f;
    }
    return length;
}

using WhiteRun = FloorRun;

inline float whiteRunStep(WhiteRun &r, FloorClass seen, float distMm, float glitchMm)
{
    return floorRunStep(r, FloorClass::White, seen, distMm, glitchMm);
}
