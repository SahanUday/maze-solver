// ============================================================================
// mission/Parts.h  --  the parts of a run. Pure logic, no hardware.
//
// The robot tells it has left a part by something it senses, never by a clock or a position.
//
//   AExplore  Section A: explore until the marker, stop on its tile, tell the way out
//   AProve    prove the path to the marker's tile
//   AExit     back to the marker tile, out over the strip and the gap to the line
//   Line      bridge, ramp and bends, by the IR array
//   BEntry    off the line onto the entry tile; new map origin, the edge behind closed
//   BExplore  Section B: explore until the finish
//   BProve    prove the path to the finish
//
// docs/architecture/decisions/0016-cut-the-run-into-parts.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/tuning/Run.h" // enum Part, PART_COUNT

// A run skips the parts that are not built.
constexpr bool partBuilt(Part p)
{
    switch (p) {
        case Part::AExplore:
        case Part::AProve:
        case Part::AExit:
        case Part::Line:
        case Part::BEntry:
        case Part::BExplore:
        case Part::BProve:
            return true;
    }
    return false;
}

// AProve, AExit and BProve carry on a map, so cannot start a run.
constexpr bool partStartsAlone(Part p)
{
    switch (p) {
        case Part::AExplore:
        case Part::Line:
        case Part::BEntry:
        case Part::BExplore:
            return true;
        case Part::AProve:
        case Part::AExit:
        case Part::BProve:
            return false;
    }
    return false;
}

// The part works in the explorer's map frame (North = heading at the start).
constexpr bool partUsesMap(Part p)
{
    switch (p) {
        case Part::AExplore:
        case Part::AProve:
        case Part::AExit:
        case Part::BExplore:
        case Part::BProve:
            return true;
        case Part::Line:
        case Part::BEntry:
            return false;
    }
    return false;
}

struct PartRange {
    Part first = Part::AExplore;
    Part last = Part::BProve;
};

inline bool partLastBuilt(Part cap, Part &out)
{
    for (uint8_t i = static_cast<uint8_t>(cap) + 1; i > 0; --i) {
        const Part p = static_cast<Part>(i - 1);
        if (partBuilt(p)) {
            out = p;
            return true;
        }
    }
    return false;
}

inline bool partAfter(Part current, Part last, Part &next)
{
    for (uint8_t i = static_cast<uint8_t>(current) + 1; i <= static_cast<uint8_t>(last); ++i) {
        if (partBuilt(static_cast<Part>(i))) {
            next = static_cast<Part>(i);
            return true;
        }
    }
    return false;
}
