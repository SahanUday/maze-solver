// ============================================================================
//  store/StoreWriter.h  --  writes a few blocks to the EEPROM without stopping the run, then reads
//  them back. Pure logic, no Arduino.h - testable under env:native.
//
//  A byte takes about 3.4 ms to write, so a save of a few hundred bytes would stop the control loop
//  for over a second if it waited. Instead the blocks are encoded into the writer's buffer at the
//  moment of the save (the map goes on changing after it), and each storeWriterTick() does what it
//  can without waiting: if the last write has not finished it returns, otherwise it reads on and
//  starts at most one write, of the first byte that differs (a byte already right is not written,
//  so it does not wear). Once every byte is right it reads them all back; a byte that is wrong
//  starts the writing once more, and a second miss fails the save.
//
//    storeWriterClear()  storeWriterAdd() ... storeWriterStart()   then storeWriterTick() until
//    the state is Verified or Failed.
//
//  docs/architecture/modules/storage.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "store/EepromPort.h"
#include "store/MapStore.h"

// The largest save: the header, map A and one slot of map B.
constexpr uint16_t STORE_WRITER_BUFFER = STORE_HEADER_BYTES + STORE_MAP_A_BYTES + STORE_MAP_B_BYTES;
constexpr uint8_t STORE_WRITER_REGIONS = 3;
// Bytes read per tick at most. A read takes about 1 us on the AVR; this bounds the time a tick
// spends.
constexpr uint8_t STORE_WRITER_READS_PER_TICK = 64;
constexpr uint8_t STORE_WRITER_TRIES = 2;

enum class SaveState : uint8_t { Idle, Writing, Verifying, Verified, Failed };

struct StoreRegion {
    uint16_t addr = 0;   // in the EEPROM
    uint16_t offset = 0; // in the buffer
    uint16_t len = 0;
};

struct StoreWriter {
    uint8_t buf[STORE_WRITER_BUFFER] = {};
    StoreRegion region[STORE_WRITER_REGIONS];
    uint8_t regions = 0;
    uint16_t used = 0;
    uint8_t at = 0;   // the region the cursor is in
    uint16_t pos = 0; // the byte in it
    SaveState state = SaveState::Idle;
    uint8_t tries = 0;
    uint16_t written = 0; // bytes written by this save, for the log
};

inline bool storeWriterBusy(const StoreWriter &w)
{
    return w.state == SaveState::Writing || w.state == SaveState::Verifying;
}

// Begin building a save. Not while one is in progress.
inline void storeWriterClear(StoreWriter &w)
{
    w.regions = 0;
    w.used = 0;
}

// Room for `len` bytes to go to `addr`: encode into the pointer returned. Null if it does not fit.
inline uint8_t *storeWriterAdd(StoreWriter &w, uint16_t addr, uint16_t len)
{
    if (w.regions >= STORE_WRITER_REGIONS || w.used + len > STORE_WRITER_BUFFER) {
        return nullptr;
    }
    StoreRegion &r = w.region[w.regions++];
    r.addr = addr;
    r.offset = w.used;
    r.len = len;
    w.used = static_cast<uint16_t>(w.used + len);
    return &w.buf[r.offset];
}

inline void storeWriterStart(StoreWriter &w)
{
    w.at = 0;
    w.pos = 0;
    w.tries = 0;
    w.written = 0;
    w.state = w.regions == 0 ? SaveState::Verified : SaveState::Writing;
}

// One step, never waiting. `maxReads` bounds the bytes read in it.
inline SaveState storeWriterTick(StoreWriter &w, const EepromPort &p,
                                 uint8_t maxReads = STORE_WRITER_READS_PER_TICK)
{
    if (!storeWriterBusy(w) || !p.ready(p.ctx)) {
        return w.state;
    }
    for (uint8_t n = 0; n < maxReads; ++n) {
        if (w.at >= w.regions) {
            w.at = 0;
            w.pos = 0;
            if (w.state == SaveState::Writing) {
                w.state = SaveState::Verifying;
                continue;
            }
            w.state = SaveState::Verified;
            return w.state;
        }
        const StoreRegion &r = w.region[w.at];
        const uint16_t addr = static_cast<uint16_t>(r.addr + w.pos);
        const uint8_t want = w.buf[r.offset + w.pos];
        const uint8_t have = p.read(p.ctx, addr);
        if (++w.pos >= r.len) {
            ++w.at;
            w.pos = 0;
        }
        if (have == want) {
            continue;
        }
        if (w.state == SaveState::Writing) {
            p.write(p.ctx, addr, want);
            ++w.written;
            return w.state; // busy until it finishes
        }
        // Read back wrong: write it all once more, then give up.
        w.at = 0;
        w.pos = 0;
        w.state = ++w.tries < STORE_WRITER_TRIES ? SaveState::Writing : SaveState::Failed;
        return w.state;
    }
    return w.state;
}
