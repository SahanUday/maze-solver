// ============================================================================
//  mission/RunSave.h  --  when the run's maps are saved. Pure logic, no hardware, no Arduino.h -
//  testable under env:native.
//
//  The mission does not know about the EEPROM: this watches it after each tick and says a save is
//  due:
//
//    - when Section A's last part has ended (before AExit), the robot standing still: map A with
//      the marker's tile, the way out of it and the proved length, if Section A found a way out in
//      this run. It first makes both slots of map B unreadable: a fresh map A must never pair with
//      an old map B (ADR 0032, 0033);
//    - at the first finish (Section B's finish told: the robot has stopped on the tile, and the
//      race clock stopped there too, rules p.5): map B with the finish;
//    - when the proof has ended (BProve done): map B again, with the proved length.
//
//  A save waits for every byte (about 3.4 ms each, a second or so in all), so the caller makes it
//  with the robot standing still and its motors cut: runSaveDue() says when, runSaveNow() writes
//  and reads back. Nothing else runs meanwhile; the heading, the encoders and the ultrasonic
//  readings do not change on a robot at rest, and the scheduler takes the late tick as one.
//
//  Map B goes to the slot not holding the newest good copy, so a save cut by a power-off leaves the
//  one before it. Only in a run that may overwrite the maps (explore mode, `armed`), and the safe
//  run's corrections (`writeBack`): at its end, the map it drove, with its proved length cleared.
//  ADR 0030, docs/architecture/modules/storage.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "mission/MissionManager.h"
#include "store/EepromPort.h"
#include "store/MapStore.h"

struct RunSave {
    EepromPort port;    // not plugged: nothing is saved
    bool armed = false; // this run may overwrite the stored maps (explore mode)
    // The safe run saves a map it had to correct, once it has ended on the finish: the fast run
    // then drives the corrected map (ADR 0038).
    bool writeBack = false;
    bool correctedSeen = false;

    bool sectionASeen = false;
    bool finishSeen = false;
    bool proofSeen = false;
    bool due = false;    // a save is due
    bool dueA = false;   // ... and includes map A (and unreadies map B)
    bool dueB = false;   // ... and includes map B
    bool failed = false; // the last save could not be read back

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

// A save is due: stop the robot, then runSaveNow().
inline bool runSaveDue(const RunSave &rs)
{
    return rs.due;
}

// The last save could not be read back right.
inline bool runSaveFailed(const RunSave &rs)
{
    return rs.failed;
}

namespace run_save_detail
{

// Section A found the way out of the marker's tile in this run, and its last part has ended: the
// next part has begun (AExit or after), or the run ended with it.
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

// After each mission tick: note a save the run has just made due.
inline void runSaveTick(RunSave &rs, const MissionManager &ms)
{
    if (!eepromPlugged(rs.port)) {
        return;
    }
    if (rs.writeBack && !rs.correctedSeen && ms.stage == RunStage::Done) {
        // A wall the run found that the kept map did not have: the map that drove the run to the
        // finish is the one to keep. Map A's save makes map B unreadable first, so B goes with it.
        const bool a = ms.explore.edits > 0;
        const bool b = ms.exploreB.edits > 0;
        if (a || b) {
            rs.correctedSeen = true;
            rs.due = true;
            rs.dueA = a;
            rs.dueB = true;
        }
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
    }
    if (rs.finishSeen && !rs.proofSeen && ms.part == Part::BProve && ms.stage == RunStage::Done) {
        rs.proofSeen = true;
        rs.due = true;
        rs.dueB = true;
    }
}

// Writes the save that is due and reads it back, waiting for the chip. A block that does not read
// back does not stop the next one; the save is `failed` if any did not. Map A comes with map B
// made unreadable first, and is not written if that failed (the old map A then still pairs with
// the old map B). When map B reads back, its slot becomes the newest good one.
inline bool runSaveNow(RunSave &rs, const MissionManager &ms)
{
    const bool withA = rs.dueA;
    const bool withB = rs.dueB;
    rs.due = false;
    rs.dueA = false;
    rs.dueB = false;
    rs.written = 0;

    const EepromPort &p = rs.port;
    const bool headerOk = storeSaveHeader(p, &rs.written);
    bool ok = headerOk;
    if (headerOk && withA) {
        if (storeInvalidateMapB(p, &rs.written)) {
            rs.goodSlot = -1;
            rs.goodSeq = 0;
            StoredMarker marker;
            marker.known = ms.marker.tileKnown;
            marker.tile = ms.marker.tile;
            marker.exitKnown = ms.marker.exitKnown;
            marker.exit = static_cast<uint8_t>(ms.marker.exitDir);
            marker.proved = rs.writeBack && ms.explore.edits > 0 ? 0 : ms.proveA.proved;
            ok = storeSaveMapA(p, ms.explore.map, marker, &rs.written) && ok;
        } else {
            ok = false;
        }
    }
    if (headerOk && withB) {
        StoredRun run;
        run.finishKnown = ms.sectionB.finishKnown;
        run.finish = ms.sectionB.finish;
        // A corrected map's route is not the one that was proved.
        run.proved = rs.writeBack && (ms.exploreB.edits > 0 || ms.explore.edits > 0)
                         ? 0
                         : ms.sectionB.proved;
        const uint8_t slot = rs.goodSlot < 0 ? 0 : static_cast<uint8_t>(1 - rs.goodSlot);
        const uint16_t seq = rs.goodSlot < 0 ? 0 : static_cast<uint16_t>(rs.goodSeq + 1);
        if (storeSaveMapB(p, slot, seq, ms.exploreB.map, run, &rs.written)) {
            rs.goodSlot = static_cast<int8_t>(slot);
            rs.goodSeq = seq;
        } else {
            ok = false;
        }
    }
    rs.failed = !ok;
    return ok;
}
