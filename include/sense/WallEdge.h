// ============================================================================
//  sense/WallEdge.h  --  where a side wall begins or ends along the path, from one side
//  sensor's readings and the odometer. No hardware, no Arduino.h - testable under env:native.
//
//  The walls of a tile end at its boundary, so the place a side wall starts or stops is a tile
//  boundary measured, whatever size the tile is. The step turns these into its cell centres
//  (mission/StepCell.h).
//    sideEdgeStep()   one tick of a side reading -> an edge, now and then
//  docs/architecture/modules/wall_sense.md
// ============================================================================

#pragma once

#include <stdint.h>

enum class SideClass : uint8_t { Unknown, Wall, Open };

struct EdgeParams {
    uint16_t wallMaxMm = 0; // a reading below this is the tile's own side wall
    uint16_t openMinMm = 0; // above this, open (the next wall over, or nothing); between: no word
    uint8_t confirm = 2;    // readings of the new class in a row that make an edge
};

// An edge: the wall began (`rising`) or ended, half way between the last reading of the old class
// and the first of the new one, on the odometer. `wallMm` is the wall's reading next to it.
struct EdgeEvent {
    bool rising = false;
    float distMm = 0.0f;
    uint16_t wallMm = 0;
};

struct SideEdge {
    SideClass cls = SideClass::Unknown; // what the side has been
    float lastOldMm = 0.0f;             // the odometer at its last reading
    SideClass pending = SideClass::Unknown;
    uint8_t pendingCount = 0;
    float pendingFirstMm = 0.0f; // the odometer at the first reading of the pending class
    uint16_t lastReading = 0;
    bool have = false;
    uint16_t wallMm = 0; // the latest reading while it was a wall
};

inline void sideEdgeReset(SideEdge &e)
{
    e = SideEdge{};
}

// Feed one tick. Only a fresh reading (one that differs from the last) counts: the sensor refreshes
// every few ticks and holds its value between. A reading between the two thresholds says nothing
// (the beam half on a wall's end). True when an edge is confirmed; `ev` holds it.
inline bool sideEdgeStep(SideEdge &e, bool valid, uint16_t mm, float distMm, const EdgeParams &p,
                         EdgeEvent &ev)
{
    if (!valid || (e.have && mm == e.lastReading)) {
        return false;
    }
    e.have = true;
    e.lastReading = mm;
    SideClass c = SideClass::Unknown;
    if (mm < p.wallMaxMm) {
        c = SideClass::Wall;
    } else if (mm > p.openMinMm) {
        c = SideClass::Open;
    }
    if (c == SideClass::Unknown) {
        return false;
    }
    if (e.cls == SideClass::Unknown || c == e.cls) {
        e.cls = c;
        e.lastOldMm = distMm;
        e.pending = SideClass::Unknown;
        e.pendingCount = 0;
        if (c == SideClass::Wall) {
            e.wallMm = mm;
        }
        return false;
    }
    if (e.pending != c) {
        e.pending = c;
        e.pendingFirstMm = distMm;
        e.pendingCount = 0;
    }
    ++e.pendingCount;
    if (c == SideClass::Wall) {
        e.wallMm = mm;
    }
    if (e.pendingCount < p.confirm) {
        return false;
    }
    ev.rising = c == SideClass::Wall;
    ev.distMm = 0.5f * (e.lastOldMm + e.pendingFirstMm);
    ev.wallMm = e.wallMm;
    e.cls = c;
    e.lastOldMm = distMm;
    e.pending = SideClass::Unknown;
    e.pendingCount = 0;
    return true;
}
