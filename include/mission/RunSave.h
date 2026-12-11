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
//    - at the first finish too: the line's shape as this run drove it (motion/LineProfile.h);
//    - when the proof has ended (BProve done): map B again, with the proved length, unless what
//      the proof recorded has left the map with no way to the finish (the copy saved there stays).
//
//  A save waits for every byte (about 3.4 ms each, a second or so in all), so the caller makes it
//  with the robot standing still and its motors cut: runSaveDue() says when, runSaveNow() writes
//  and reads back. Nothing else runs meanwhile; the heading, the encoders and the ultrasonic
//  readings do not change on a robot at rest, and the scheduler takes the late tick as one.
//
//  Map B goes to the slot not holding the newest good copy, so a save cut by a power-off leaves the
//  one before it. These are made only in a run that may overwrite the maps (explore mode, `armed`).
//  The safe run saves its corrections (`writeBack`, ADR 0038): when it has ended, each map it
//  changed that still has a way to its goal, with the proved length cleared. It leaves the other
//  map as it is. It saves the line it drove too, as the explore's settings drive it: the bends the
//  fast run slows for (motion/LineProfile.h). ADR 0030, docs/architecture/modules/storage.md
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
    // The safe run saves a map it had to correct, once it has ended on the finish: the fast run
    // then drives the corrected map.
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
// Takes the mission to search its maps for a way to their goals (the planner's scratch).
inline void runSaveTick(RunSave &rs, MissionManager &ms)
{
    if (!eepromPlugged(rs.port)) {
        return;
    }
    if (rs.writeBack && !rs.correctedSeen && ms.stage == RunStage::Done) {
        // A wall the run found that the kept map did not have. A reading that has cut the map's
        // own way to the goal is not kept: the fast run would be refused.
        rs.correctedSeen = true;
        rs.dueA = ms.explore.edits > 0 &&
                  keptRunDrivable(ms.explore.map, static_cast<StoreMapA::Index>(ms.marker.tile));
        rs.dueB =
            ms.exploreB.edits > 0 &&
            keptRunDrivable(ms.exploreB.map, static_cast<StoreMapB::Index>(ms.sectionB.finish));
        // The line as the safe run drove it, at the explore's settings: the fast run's bends.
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

// Writes the save that is due and reads it back, waiting for the chip. A block that does not read
// back does not stop the next one; the save is `failed` if any did not. An exploring run's map A
// comes with map B made unreadable first, and is not written if that failed (the old map A then
// still pairs with the old map B); a correction is of the same course, so map B stays. When map B
// reads back, its slot becomes the newest good one.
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
