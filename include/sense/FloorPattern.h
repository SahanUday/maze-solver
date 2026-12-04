// ============================================================================
//  sense/FloorPattern.h  --  what the IR array sees as the robot drives: the approach marker, the
//  gap before the bridge and Section B's white finish tile. No hardware, no Arduino.h - testable
//  under env:native.
//
//  The marker is a white frame around a black box (measured on the robot: white ~36 mm, black
//  ~118 mm, white ~37 mm along the path), so crossing it gives white - black - white. After the
//  maze's exit the floor ends in a gap (~37 mm) before the ramp: every channel reads the top of
//  the ADC scale, because nothing is under the array. The finish is a long white (~215 mm).
//    classifyFloor()   one sweep -> Black / White / Air / Mixed
//    FloorPattern      runs of those along the path -> Marker, Gap
//    FloorRun          how long one class under the array has lasted -> Section B's finish (white,
//                      WhiteRun), the line's end onto the maze floor (black)
//  docs/architecture/modules/floor_pattern.md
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

// `airCounts` and `airChannels`: a sweep is Air when at least `airChannels` of the channels read
// `airCounts` or more. The black floor reads ~1000 and the black tape ~1020 on a few channels, so
// it takes most of the array above ~1010 at once to be air. airCounts == 0 turns Air off.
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

// Section B's floor on the team's arena reads 1019-1023 on every channel (robot, 2026-12-04), as
// high as nothing under the array: where no gap or crest can be, "air" is the darkest floor. The
// line's end and marker B are read through this (ADR 0037).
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
    // The far frame is reported once it is this long (0 = frameMinMm): a robot that stops on the
    // marker's centre has the array only 25-30 mm into it, and must hear the marker before it
    // stops, not after it starts again.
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
    // The last three finished runs, oldest first, and the one in progress.
    PatternRun done[3];
    uint8_t doneCount = 0;
    FloorClass cls = FloorClass::Black; // the accepted class of the run in progress
    float runStartMm = 0.0f;
    bool started = false;
    // A different class seen but not yet accepted.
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

// Feed one sweep: the class and the odometer position of the array's sensing line. A Mixed sweep
// (an edge, the line) never changes the run in progress. On a Marker, `centreMm` is the middle of
// the marker's black box.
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
            // The change is real: the old run ended where the new class first appeared.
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

    // The far frame is under way and already long enough: white, black, white.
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

// The marker is under the array as far as the path goes: its near frame and black box are complete
// and the far frame has begun, however short. For a robot that has stopped a little short of the
// tile's centre, with the far frame not yet at its reporting length.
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

// The marker is being crossed and not yet told: its near frame is done and the array is on the
// black box, or on a far frame not yet long enough. `tellByMm` is where on the array's line the
// marker is told at the latest (the longest box the windows allow, then the far frame accepted and
// long enough). For a robot whose move ends short of that, to go on until the marker is told.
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

// How far the array has run over one floor class without a break: Section B's finish is the only
// long white there (WhiteRun), and the line's end is black floor after the board (LineFollow.h).
// Fed every sweep with the odometer, so the length is along the path; a turn in place adds nothing.
// A break of any other class (Mixed too) ends the run once it has lasted `glitchMm` of travel,
// either way; a shorter one is bridged. Backing up behind where the run began ends it.
struct FloorRun {
    bool on = false;
    float startMm = 0.0f;  // where the run began
    bool breaking = false; // a sweep of another class, since breakStartMm
    float breakStartMm = 0.0f;
};

inline void floorRunReset(FloorRun &r)
{
    r = FloorRun{};
}

// Feed one sweep; returns the run of `want` so far, 0 off it.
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
    // During a break, the run up to it: the break counts only once the class is back.
    const float length = (r.breaking ? r.breakStartMm : distMm) - r.startMm;
    if (length < 0.0f) {
        r.on = false;
        r.breaking = false;
        return 0.0f;
    }
    return length;
}

// The white run Section B's finish is told by.
using WhiteRun = FloorRun;

inline void whiteRunReset(WhiteRun &r)
{
    floorRunReset(r);
}

inline float whiteRunStep(WhiteRun &r, FloorClass seen, float distMm, float glitchMm)
{
    return floorRunStep(r, FloorClass::White, seen, distMm, glitchMm);
}
