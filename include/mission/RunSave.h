// ============================================================================
// mission/RunSave.h  --  when the run's maps are saved. Pure logic, no hardware, no Arduino.h.
//
// It watches the mission after each tick and says a save is due:
//   - Section A over: map A with the marker and the way out. Both map B slots are first made
//     unreadable, so a new map A never pairs with an old map B (ADR 0032, 0033);
//   - first finish: map B with the finish, and the line's shape;
//   - proof over: map B again with the proved length, if it still has a way to the finish.
// The safe run (`writeBack`) saves only the maps it corrected, and the line it drove.
//
// A save waits for the chip (about 3.4 ms a byte), so the robot stands with its motors cut. Map B
// alternates between two slots, so a power-off during a save leaves the one before.
// docs/architecture/modules/storage.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "mission/KeptRun.h"
#include "mission/MissionManager.h"
#include "store/EepromPort.h"
#include "store/MapStore.h"

struct RunSave {
    EepromPort port;    // not plugged: nothing is saved
    bool armed = false; // this run may overwrite the stored maps (explore mode)
    // The safe run saves a corrected map once it has ended on the finish.
    bool writeBack = false;
    bool correctedSeen = false;

    bool sectionASeen = false;
    bool finishSeen = false;
    bool proofSeen = false;
    bool due = false;     // a save is due
    bool dueA = false;    // ... and includes map A (when armed, unreadying map B)
    bool dueB = false;    // ... and includes map B
    bool dueLine = false; // ... and includes the line's shape
    bool failed = false;  // the last save could not be read back

    int8_t goodSlot = -1; // map B's newest good slot, or -1
    uint16_t goodSeq = 0;
    uint16_t written = 0; // bytes the last save had to write, for the log
};

// `st` is what the EEPROM held at boot (storeCheck()).
inline void runSaveInit(RunSave &rs, const EepromPort &port, const StoreStatus &st)
{
    rs = RunSave{};
    rs.port = port;
    rs.goodSlot = st.mapB;
    rs.goodSeq = st.seqB;
}

inline void runSaveArm(RunSave &rs, bool armed)
{
    rs.armed = armed;
}

inline void runSaveWriteBack(RunSave &rs, bool writeBack)
{
    rs.writeBack = writeBack;
}

inline bool runSaveDue(const RunSave &rs)
{
    return rs.due;
}

inline bool runSaveFailed(const RunSave &rs)
{
    return rs.failed;
}

namespace run_save_detail
{

// Section A found the way out in this run and its last part has ended.
inline bool sectionAOver(const MissionManager &ms)
{
    if (!ms.marker.exitKnown) {
        return false;
    }
    const bool laterPart = static_cast<uint8_t>(ms.part) > static_cast<uint8_t>(Part::AProve);
    const bool endedHere =
        ms.stage == RunStage::Done && (ms.part == Part::AExplore || ms.part == Part::AProve);
    return (laterPart && ms.stage != RunStage::Fault) || endedHere;
}

} // namespace run_save_detail

// After each mission tick: note a save that has just become due.
inline void runSaveTick(RunSave &rs, MissionManager &ms)
{
    if (!eepromPlugged(rs.port)) {
        return;
    }
    if (rs.writeBack && !rs.correctedSeen && ms.stage == RunStage::Done) {
        // A correction that has cut the map's way to the goal is not kept.
        rs.correctedSeen = true;
        rs.dueA = ms.explore.edits > 0 &&
                  keptRunDrivable(ms.explore.map, static_cast<StoreMapA::Index>(ms.marker.tile));
        rs.dueB =
            ms.exploreB.edits > 0 &&
            keptRunDrivable(ms.exploreB.map, static_cast<StoreMapB::Index>(ms.sectionB.finish));
        // The line as driven at the explore's settings: the fast run's bends.
        rs.dueLine =
            ms.lineRec.on && ms.lineRec.profile.count >= 2 && lineProfileReplaces(ms.lineRec);
        rs.due = rs.dueA || rs.dueB || rs.dueLine;
    }
    if (!rs.armed) {
        return;
    }
    if (!rs.sectionASeen && run_save_detail::sectionAOver(ms)) {
        rs.sectionASeen = true;
        rs.due = true;
        rs.dueA = true;
    }
    if (!rs.finishSeen && ms.sectionB.finishKnown) {
        rs.finishSeen = true;
        rs.due = true;
        rs.dueB = true;
        rs.dueLine = ms.lineRec.on && ms.lineRec.profile.count >= 2;
    }
    if (rs.finishSeen && !rs.proofSeen && ms.part == Part::BProve && ms.stage == RunStage::Done) {
        rs.proofSeen = true;
        if (keptRunDrivable(ms.exploreB.map, static_cast<StoreMapB::Index>(ms.sectionB.finish))) {
            rs.due = true;
            rs.dueB = true;
        }
    }
}

// Writes the due save and reads it back; `failed` if any block did not. Map A is written only
// after map B is made unreadable.
inline bool runSaveNow(RunSave &rs, const MissionManager &ms)
{
    const bool withA = rs.dueA;
    const bool withB = rs.dueB;
    const bool withLine = rs.dueLine;
    rs.due = false;
    rs.dueA = false;
    rs.dueB = false;
    rs.dueLine = false;
    rs.written = 0;

    const EepromPort &p = rs.port;
    const bool headerOk = storeSaveHeader(p, &rs.written);
    bool ok = headerOk;
    if (headerOk && withA) {
        const bool unready = !rs.writeBack;
        if (!unready || storeInvalidateMapB(p, &rs.written)) {
            if (unready) {
                rs.goodSlot = -1;
                rs.goodSeq = 0;
            }
            StoredMarker marker;
            marker.known = ms.marker.tileKnown;
            marker.tile = ms.marker.tile;
            marker.exitKnown = ms.marker.exitKnown;
            marker.exit = static_cast<uint8_t>(ms.marker.exitDir);
            marker.proved = rs.writeBack ? 0 : ms.proveA.proved; // a corrected map is unproved
            ok = storeSaveMapA(p, ms.explore.map, marker, &rs.written) && ok;
        } else {
            ok = false;
        }
    }
    if (headerOk && withB) {
        StoredRun run;
        run.finishKnown = ms.sectionB.finishKnown;
        run.finish = ms.sectionB.finish;
        run.proved = rs.writeBack ? 0 : ms.sectionB.proved;
        const uint8_t slot = rs.goodSlot < 0 ? 0 : static_cast<uint8_t>(1 - rs.goodSlot);
        const uint16_t seq = rs.goodSlot < 0 ? 0 : static_cast<uint16_t>(rs.goodSeq + 1);
        if (storeSaveMapB(p, slot, seq, ms.exploreB.map, run, &rs.written)) {
            rs.goodSlot = static_cast<int8_t>(slot);
            rs.goodSeq = seq;
        } else {
            ok = false;
        }
    }
    if (headerOk && withLine) {
        ok = storeSaveLine(p, ms.lineRec.profile, &rs.written) && ok;
    }
    rs.failed = !ok;
    return ok;
}
