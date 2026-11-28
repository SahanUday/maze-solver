// ============================================================================
//  mission/RunSave.h  --  when the run's maps are saved. Pure logic, no hardware, no Arduino.h -
//  testable under env:native.
//
//  The mission does not know about the EEPROM: this watches it after each tick and saves
//
//    - at the first finish (Section B's finish told, the moment the run clock stops): map A, if
//      Section A was explored in this run, and map B with the finish;
//    - when the proof has ended (BProve done): map B again, with the proved length.
//
//  Map B goes to the slot not holding the newest good copy, so a save cut by a power-off leaves the
//  one before it. Only in a run that may overwrite the maps (explore mode, `armed`). The writing is
//  spread over ticks (StoreWriter.h): runSaveService() moves it on, and can be called between ticks
//  too. ADR 0026, docs/architecture/modules/storage.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "mission/MissionManager.h"
#include "store/EepromPort.h"
#include "store/MapStore.h"
#include "store/StoreWriter.h"

struct RunSave {
    EepromPort port; // not plugged: nothing is saved
    StoreWriter writer;
    bool armed = false; // this run may overwrite the stored maps (explore mode)

    bool finishSeen = false;
    bool proofSeen = false;
    bool pending = false;  // a save is due and waits for the writer to be free
    bool pendingA = false; // ... and includes map A

    int8_t goodSlot = -1; // map B's newest good slot, or -1
    uint16_t goodSeq = 0;
    int8_t jobSlot = -1; // the slot the save in progress writes, or -1
    uint16_t jobSeq = 0;
    uint8_t saves = 0; // saves started in this run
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

// A save is being written, or waits to be.
inline bool runSaveBusy(const RunSave &rs)
{
    return rs.pending || storeWriterBusy(rs.writer);
}

// The last save could not be read back right.
inline bool runSaveFailed(const RunSave &rs)
{
    return rs.writer.state == SaveState::Failed;
}

namespace run_save_detail
{

inline StoredRun runOf(const MissionManager &ms)
{
    StoredRun r;
    r.finishKnown = ms.sectionB.finishKnown;
    r.finish = ms.sectionB.finish;
    r.proved = ms.sectionB.proved;
    return r;
}

// Encode the save into the writer and start it.
inline void begin(RunSave &rs, const MissionManager &ms, bool withA)
{
    StoreWriter &w = rs.writer;
    storeWriterClear(w);
    StoreSink h = storeSinkToBuffer(storeWriterAdd(w, STORE_HEADER_ADDR, STORE_HEADER_BYTES),
                                    StoreBlock::Header);
    storeEncodeHeader(h);
    if (withA) {
        StoreSink a = storeSinkToBuffer(storeWriterAdd(w, STORE_MAP_A_ADDR, STORE_MAP_A_BYTES),
                                        StoreBlock::MapA);
        storeEncodeMapA(a, ms.explore.map);
    }
    rs.jobSlot = rs.goodSlot < 0 ? 0 : static_cast<int8_t>(1 - rs.goodSlot);
    rs.jobSeq = rs.goodSlot < 0 ? 0 : static_cast<uint16_t>(rs.goodSeq + 1);
    StoreSink b =
        storeSinkToBuffer(storeWriterAdd(w, STORE_MAP_B_ADDR[rs.jobSlot], STORE_MAP_B_BYTES),
                          storeMapBId(static_cast<uint8_t>(rs.jobSlot)));
    storeEncodeMapB(b, rs.jobSeq, ms.exploreB.map, runOf(ms));
    storeWriterStart(w);
    ++rs.saves;
}

inline void request(RunSave &rs, bool withA)
{
    rs.pending = true;
    rs.pendingA = rs.pendingA || withA;
}

} // namespace run_save_detail

// Moves the writing on; never waits. When it ends, the slot it wrote becomes the newest good one.
inline void runSaveService(RunSave &rs)
{
    if (!eepromPlugged(rs.port) || !storeWriterBusy(rs.writer)) {
        return;
    }
    if (storeWriterTick(rs.writer, rs.port) == SaveState::Verified && rs.jobSlot >= 0) {
        rs.goodSlot = rs.jobSlot;
        rs.goodSeq = rs.jobSeq;
        rs.jobSlot = -1;
    }
}

// After each mission tick: start a save the run has just made due, or one that was waiting.
inline void runSaveTick(RunSave &rs, const MissionManager &ms)
{
    if (!eepromPlugged(rs.port) || !rs.armed) {
        return;
    }
    if (!rs.finishSeen && ms.sectionB.finishKnown) {
        rs.finishSeen = true;
        const bool exploredA = maze::explorerVisited(ms.explore.map, StoreMapA::kStart);
        run_save_detail::request(rs, exploredA);
    }
    if (rs.finishSeen && !rs.proofSeen && ms.part == Part::BProve && ms.stage == RunStage::Done) {
        rs.proofSeen = true;
        run_save_detail::request(rs, false);
    }
    if (rs.pending && !storeWriterBusy(rs.writer)) {
        const bool withA = rs.pendingA;
        rs.pending = false;
        rs.pendingA = false;
        run_save_detail::begin(rs, ms, withA);
    }
    runSaveService(rs);
}
