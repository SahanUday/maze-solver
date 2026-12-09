// ============================================================================
//  store/MapStore.h  --  the EEPROM layout: the line calibration and both maps, kept between
//  power-ups. Pure logic, no Arduino.h - testable under env:native.
//
//  One layout at fixed addresses, past the old calibration record at address 0, which is read to
//  move it into the layout and then retired (ADR 0030):
//
//    header        magic, layout version                        STORE_HEADER_ADDR
//    calibration   the IR line calibration                      STORE_CAL_ADDR
//    map A         Section A's 7x7 map, the marker's tile,     STORE_MAP_A_ADDR
//                  the way out of it and the proved length
//    map B x 2     Section B's 17x17 map and the run's finish,  STORE_MAP_B_ADDR[0..1]
//                  in two slots written in turn, newest wins
//    line          the line's shape as the explore drove it     STORE_LINE_ADDR
//                  (motion/LineProfile.h)
//
//  Each block is its payload then a CRC-16 of it, and the CRC begins with the block's format
//  version and its id: a block written in another format, or copied to another address, is refused
//  like a damaged one, and a change to one block's format costs only that block. The header's
//  version says where the blocks are. Every value is written byte by byte, low byte first: never a
//  struct copied whole, whose padding differs between the AVR and the host.
//
//    storeCheck()       which blocks are good
//    storeRead*()       a block back into the robot's own types, if it is good
//    storeSave*()       a block to the EEPROM, waiting for every byte, then read back; once more
//                       if it did not read back right
//    storeLoadCalibration()  the calibration at boot, moving the old record into the layout
//
//  A save waits for the chip (a byte takes about 3.4 ms): it is made with the robot standing still
//  (mission/RunSave.h). Bytes that already hold their value are not written.
//
//  docs/architecture/modules/storage.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "Maze.h"
#include "motion/LineProfile.h"
#include "sense/LineSense.h"
#include "spec/fixed/Hardware.h"
#include "spec/fixed/Rules.h"
#include "store/EepromPort.h"

using StoreMapA = maze::ExplorerT<SECTION_A_SIZE_TILES>;
using StoreMapB = maze::ExplorerT<SECTION_B_SIZE_TILES>;

constexpr uint16_t STORE_MAGIC = 0x4D53; // "MS"
// Bumped when a block moves: every block is then refused. Never for a change inside a block.
constexpr uint8_t STORE_LAYOUT_VERSION = 1;
// Each block's format: bumped when that block's size or meaning changes, and only it is refused.
constexpr uint8_t STORE_CAL_FORMAT = 1;
constexpr uint8_t STORE_MAP_A_FORMAT = 3;
constexpr uint8_t STORE_MAP_B_FORMAT = 1;
constexpr uint8_t STORE_LINE_FORMAT = 1;

// Ids that seed each block's CRC.
enum class StoreBlock : uint8_t {
    Header = 1,
    Calibration = 2,
    MapA = 3,
    MapB0 = 4,
    MapB1 = 5,
    Line = 6
};

// Section B's run, kept with its map: the tile the finish was told on and the proved path.
struct StoredRun {
    bool finishKnown = false;
    uint16_t finish = 0; // map B index of the finish tile
    uint16_t proved = 0; // the proved path's length in tiles; 0 = not proved
};

// Section A's run, kept with its map: the tile the marker was told on, the edge of that tile the
// way out of the maze leaves by (a maze::Dir, the map's own frame) and the proved path's length.
struct StoredMarker {
    bool known = false;
    uint8_t tile = 0; // map A index of the marker's tile
    bool exitKnown = false;
    uint8_t exit = 0;    // the edge of the marker's tile the way out leaves by: a maze::Dir
    uint16_t proved = 0; // the proved path's length in tiles from the start tile; 0 = not proved
};

// ---- Sizes and addresses
// -------------------------------------------------------------------------
constexpr uint16_t STORE_CRC_BYTES = 2;
constexpr uint16_t STORE_HEADER_PAYLOAD = 3; // magic, version
constexpr uint16_t STORE_CAL_PAYLOAD = IR_CHANNEL_COUNT * (2 + 2 + 4);
static_assert(sizeof(StoreMapA::Index) == sizeof(uint8_t),
              "StoredMarker::tile holds a map A index");
constexpr uint16_t STORE_MARKER_PAYLOAD = 1 + 1 + 1 + 1 + 2;
constexpr uint16_t STORE_MAP_A_PAYLOAD =
    StoreMapA::kCells + sizeof(StoreMapA::visited) + STORE_MARKER_PAYLOAD;
constexpr uint16_t STORE_RUN_PAYLOAD = 1 + 2 + 2;
constexpr uint16_t STORE_MAP_B_PAYLOAD =
    2 + StoreMapB::kCells + sizeof(StoreMapB::visited) + STORE_RUN_PAYLOAD; // sequence first

constexpr uint16_t STORE_HEADER_BYTES = STORE_HEADER_PAYLOAD + STORE_CRC_BYTES;
constexpr uint16_t STORE_CAL_BYTES = STORE_CAL_PAYLOAD + STORE_CRC_BYTES;
constexpr uint16_t STORE_MAP_A_BYTES = STORE_MAP_A_PAYLOAD + STORE_CRC_BYTES;
constexpr uint16_t STORE_MAP_B_BYTES = STORE_MAP_B_PAYLOAD + STORE_CRC_BYTES;
constexpr uint16_t STORE_LINE_PAYLOAD = 1 + LINE_PROFILE_MAX; // count, then the headings
constexpr uint16_t STORE_LINE_BYTES = STORE_LINE_PAYLOAD + STORE_CRC_BYTES;

// The record of the firmware before this layout, at address 0 (AVR layout: no padding).
constexpr uint16_t STORE_OLD_CAL_ADDR = 0;
constexpr uint16_t STORE_OLD_CAL_MAGIC = 0x4C43; // "LC"
constexpr uint16_t STORE_OLD_CAL_BYTES = 2 + STORE_CAL_PAYLOAD + 2;

constexpr uint16_t STORE_HEADER_ADDR = 128;
constexpr uint16_t STORE_CAL_ADDR = 136;
constexpr uint16_t STORE_MAP_A_ADDR = 208;
constexpr uint16_t STORE_MAP_B_ADDR[2] = {272, 608};
constexpr uint16_t STORE_LINE_ADDR = 944;
constexpr uint16_t STORE_END = 1024;

static_assert(STORE_OLD_CAL_ADDR + STORE_OLD_CAL_BYTES <= STORE_HEADER_ADDR,
              "the layout must not touch the old calibration record");
static_assert(STORE_HEADER_ADDR + STORE_HEADER_BYTES <= STORE_CAL_ADDR, "header overlaps");
static_assert(STORE_CAL_ADDR + STORE_CAL_BYTES <= STORE_MAP_A_ADDR, "calibration overlaps");
static_assert(STORE_MAP_A_ADDR + STORE_MAP_A_BYTES <= STORE_MAP_B_ADDR[0], "map A overlaps");
static_assert(STORE_MAP_B_ADDR[0] + STORE_MAP_B_BYTES <= STORE_MAP_B_ADDR[1], "map B overlaps");
static_assert(STORE_MAP_B_ADDR[1] + STORE_MAP_B_BYTES <= STORE_LINE_ADDR, "map B overlaps");
static_assert(STORE_LINE_ADDR + STORE_LINE_BYTES <= STORE_END, "the line overruns");
static_assert(STORE_END <= EEPROM_BYTES, "the layout does not fit the EEPROM");

// ---- CRC-16/CCITT-FALSE (polynomial 0x1021, from 0xFFFF)
// -----------------------------------------
inline uint16_t storeCrcByte(uint16_t crc, uint8_t b)
{
    crc = static_cast<uint16_t>(crc ^ (static_cast<uint16_t>(b) << 8));
    for (uint8_t i = 0; i < 8; ++i) {
        crc = (crc & 0x8000u) != 0 ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                                   : static_cast<uint16_t>(crc << 1);
    }
    return crc;
}

inline uint8_t storeBlockFormat(StoreBlock id)
{
    switch (id) {
        case StoreBlock::Header:
            return STORE_LAYOUT_VERSION;
        case StoreBlock::Calibration:
            return STORE_CAL_FORMAT;
        case StoreBlock::MapA:
            return STORE_MAP_A_FORMAT;
        case StoreBlock::MapB0:
        case StoreBlock::MapB1:
            return STORE_MAP_B_FORMAT;
        case StoreBlock::Line:
            return STORE_LINE_FORMAT;
    }
    return 0;
}

// The CRC a block's payload starts from: the block's format version and its id.
inline uint16_t storeCrcSeed(StoreBlock id)
{
    return storeCrcByte(storeCrcByte(0xFFFFu, storeBlockFormat(id)), static_cast<uint8_t>(id));
}

inline StoreBlock storeMapBId(uint8_t slot)
{
    return slot == 0 ? StoreBlock::MapB0 : StoreBlock::MapB1;
}

// Is `a` a later sequence number than `b`? Correct across the wrap from 65535 to 0.
inline bool storeSeqNewer(uint16_t a, uint16_t b)
{
    return static_cast<int16_t>(static_cast<uint16_t>(a - b)) > 0;
}

// ---- Writing a block
// -----------------------------------------------------------------------------

// Each block is written, then read back; a block that does not read back right is written once
// more, and a second miss fails the save.
constexpr uint8_t STORE_WRITE_TRIES = 2;

// Where a block's bytes go: the EEPROM from `addr` on, waiting for each byte.
struct StoreSink {
    const EepromPort *port = nullptr;
    uint16_t addr = 0;
    uint16_t n = 0; // bytes put so far
    uint16_t crc = 0xFFFFu;
    uint16_t written = 0; // of them, the bytes that needed a write
};

inline StoreSink storeSink(const EepromPort &port, uint16_t addr, StoreBlock id)
{
    StoreSink s;
    s.port = &port;
    s.addr = addr;
    s.crc = storeCrcSeed(id);
    return s;
}

namespace store_detail
{

inline void raw(StoreSink &s, uint8_t b)
{
    if (eepromUpdate(*s.port, static_cast<uint16_t>(s.addr + s.n), b)) {
        ++s.written;
    }
    ++s.n;
}

inline void put8(StoreSink &s, uint8_t b)
{
    s.crc = storeCrcByte(s.crc, b);
    raw(s, b);
}

inline void put16(StoreSink &s, uint16_t v)
{
    put8(s, static_cast<uint8_t>(v));
    put8(s, static_cast<uint8_t>(v >> 8));
}

inline void put32(StoreSink &s, uint32_t v)
{
    put16(s, static_cast<uint16_t>(v));
    put16(s, static_cast<uint16_t>(v >> 16));
}

// The CRC after the payload, low byte first. Returns it.
inline uint16_t finish(StoreSink &s)
{
    const uint16_t crc = s.crc;
    raw(s, static_cast<uint8_t>(crc));
    raw(s, static_cast<uint8_t>(crc >> 8));
    return crc;
}

template <uint8_t N> inline void putMap(StoreSink &s, const maze::ExplorerT<N> &m)
{
    for (uint16_t i = 0; i < maze::ExplorerT<N>::kCells; ++i) {
        put8(s, m.cell[i]);
    }
    for (uint16_t i = 0; i < sizeof m.visited; ++i) {
        put8(s, m.visited[i]);
    }
}

} // namespace store_detail

// Each storeEncode*() writes a whole block, CRC included, and returns the CRC.
inline uint16_t storeEncodeHeader(StoreSink &s)
{
    store_detail::put16(s, STORE_MAGIC);
    store_detail::put8(s, STORE_LAYOUT_VERSION);
    return store_detail::finish(s);
}

inline uint16_t storeEncodeCalibration(StoreSink &s, const LineCalibration &cal)
{
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        store_detail::put16(s, cal.white[ch]);
    }
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        store_detail::put16(s, cal.black[ch]);
    }
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        store_detail::put32(s, cal.scale[ch]);
    }
    return store_detail::finish(s);
}

inline uint16_t storeEncodeMapA(StoreSink &s, const StoreMapA &m, const StoredMarker &marker)
{
    store_detail::putMap(s, m);
    store_detail::put8(s, marker.known ? 1 : 0);
    store_detail::put8(s, marker.tile);
    store_detail::put8(s, marker.exitKnown ? 1 : 0);
    store_detail::put8(s, marker.exit);
    store_detail::put16(s, marker.proved);
    return store_detail::finish(s);
}

inline uint16_t storeEncodeMapB(StoreSink &s, uint16_t seq, const StoreMapB &m,
                                const StoredRun &run)
{
    store_detail::put16(s, seq);
    store_detail::putMap(s, m);
    store_detail::put8(s, run.finishKnown ? 1 : 0);
    store_detail::put16(s, run.finish);
    store_detail::put16(s, run.proved);
    return store_detail::finish(s);
}

inline uint16_t storeEncodeLine(StoreSink &s, const LineProfile &line)
{
    store_detail::put8(s, line.count);
    for (uint8_t i = 0; i < LINE_PROFILE_MAX; ++i) {
        store_detail::put8(s, static_cast<uint8_t>(line.heading[i]));
    }
    return store_detail::finish(s);
}

// ---- Reading a block
// -----------------------------------------------------------------------------

namespace store_detail
{

struct Source {
    const EepromPort *port;
    uint16_t addr;
};

inline uint8_t get8(Source &src)
{
    return src.port->read(src.port->ctx, src.addr++);
}

inline uint16_t get16(Source &src)
{
    const uint8_t lo = get8(src);
    return static_cast<uint16_t>(lo | (static_cast<uint16_t>(get8(src)) << 8));
}

inline uint32_t get32(Source &src)
{
    const uint16_t lo = get16(src);
    return lo | (static_cast<uint32_t>(get16(src)) << 16);
}

// The CRC of the payload of `len` bytes read from `src`, which then stands at the stored CRC.
inline uint16_t payloadCrc(Source &src, uint16_t len, StoreBlock id)
{
    uint16_t crc = storeCrcSeed(id);
    for (uint16_t i = 0; i < len; ++i) {
        crc = storeCrcByte(crc, get8(src));
    }
    return crc;
}

// The payload of `len` bytes at `addr` matches the CRC after it.
inline bool blockGood(const EepromPort &p, uint16_t addr, uint16_t len, StoreBlock id)
{
    Source src{&p, addr};
    const uint16_t crc = payloadCrc(src, len, id);
    return get16(src) == crc;
}

// The block at `addr` is the one just written, whose CRC was `crc`: not an older good block left
// in place by a write that never reached the chip.
inline bool blockIs(const EepromPort &p, uint16_t addr, uint16_t len, StoreBlock id, uint16_t crc)
{
    Source src{&p, addr};
    return payloadCrc(src, len, id) == crc && get16(src) == crc;
}

// The calibration's payload, as storeEncodeCalibration() wrote it: the old record has the same.
inline void getCalibration(Source &src, LineCalibration &cal)
{
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        cal.white[ch] = get16(src);
    }
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        cal.black[ch] = get16(src);
    }
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        cal.scale[ch] = get32(src);
    }
}

template <uint8_t N> inline void getMap(Source &src, maze::ExplorerT<N> &m)
{
    maze::explorerInit(m);
    for (uint16_t i = 0; i < maze::ExplorerT<N>::kCells; ++i) {
        m.cell[i] = get8(src);
    }
    for (uint16_t i = 0; i < sizeof m.visited; ++i) {
        m.visited[i] = get8(src);
    }
}

inline bool headerGood(const EepromPort &p)
{
    if (!blockGood(p, STORE_HEADER_ADDR, STORE_HEADER_PAYLOAD, StoreBlock::Header)) {
        return false;
    }
    Source src{&p, STORE_HEADER_ADDR};
    const uint16_t magic = get16(src);
    return magic == STORE_MAGIC && get8(src) == STORE_LAYOUT_VERSION;
}

} // namespace store_detail

struct StoreStatus {
    bool header = false;
    bool calibration = false;
    bool mapA = false;
    int8_t mapB = -1;  // the newest good slot, or -1
    uint16_t seqB = 0; // its sequence number
    bool line = false;
};

// Which blocks are good. Without a good header of this layout version, none is.
inline StoreStatus storeCheck(const EepromPort &p)
{
    StoreStatus st;
    st.header = store_detail::headerGood(p);
    if (!st.header) {
        return st;
    }
    st.calibration =
        store_detail::blockGood(p, STORE_CAL_ADDR, STORE_CAL_PAYLOAD, StoreBlock::Calibration);
    st.mapA = store_detail::blockGood(p, STORE_MAP_A_ADDR, STORE_MAP_A_PAYLOAD, StoreBlock::MapA);
    for (uint8_t slot = 0; slot < 2; ++slot) {
        if (!store_detail::blockGood(p, STORE_MAP_B_ADDR[slot], STORE_MAP_B_PAYLOAD,
                                     storeMapBId(slot))) {
            continue;
        }
        store_detail::Source src{&p, STORE_MAP_B_ADDR[slot]};
        const uint16_t seq = store_detail::get16(src);
        if (st.mapB < 0 || storeSeqNewer(seq, st.seqB)) {
            st.mapB = static_cast<int8_t>(slot);
            st.seqB = seq;
        }
    }
    st.line = store_detail::blockGood(p, STORE_LINE_ADDR, STORE_LINE_PAYLOAD, StoreBlock::Line);
    return st;
}

inline bool storeReadCalibration(const EepromPort &p, LineCalibration &cal)
{
    if (!storeCheck(p).calibration) {
        return false;
    }
    store_detail::Source src{&p, STORE_CAL_ADDR};
    store_detail::getCalibration(src, cal);
    return true;
}

// Map A, the tile the marker was told on, the way out of it and the proved length.
inline bool storeReadMapA(const EepromPort &p, StoreMapA &m, StoredMarker &marker)
{
    if (!storeCheck(p).mapA) {
        return false;
    }
    store_detail::Source src{&p, STORE_MAP_A_ADDR};
    store_detail::getMap(src, m);
    marker.known = store_detail::get8(src) != 0;
    marker.tile = store_detail::get8(src);
    marker.exitKnown = store_detail::get8(src) != 0;
    marker.exit = store_detail::get8(src);
    marker.proved = store_detail::get16(src);
    return true;
}

// The newest good map B and its run.
inline bool storeReadMapB(const EepromPort &p, StoreMapB &m, StoredRun &run)
{
    const StoreStatus st = storeCheck(p);
    if (st.mapB < 0) {
        return false;
    }
    store_detail::Source src{&p, static_cast<uint16_t>(STORE_MAP_B_ADDR[st.mapB] + 2)};
    store_detail::getMap(src, m);
    run.finishKnown = store_detail::get8(src) != 0;
    run.finish = store_detail::get16(src);
    run.proved = store_detail::get16(src);
    return true;
}

// The line's shape. False if missing or damaged; a count past LINE_PROFILE_MAX reads as damaged.
inline bool storeReadLine(const EepromPort &p, LineProfile &line)
{
    if (!store_detail::headerGood(p) ||
        !store_detail::blockGood(p, STORE_LINE_ADDR, STORE_LINE_PAYLOAD, StoreBlock::Line)) {
        return false;
    }
    store_detail::Source src{&p, STORE_LINE_ADDR};
    const uint8_t count = store_detail::get8(src);
    if (count > LINE_PROFILE_MAX) {
        return false;
    }
    line.count = count;
    for (uint8_t i = 0; i < LINE_PROFILE_MAX; ++i) {
        line.heading[i] = static_cast<int8_t>(store_detail::get8(src));
    }
    return true;
}

// The calibration the firmware kept before this layout: magic "LC", the calibration, and the sum
// of every byte before the check plus one each. False if missing, damaged or with no usable
// channel.
inline bool storeReadOldCalibration(const EepromPort &p, LineCalibration &cal)
{
    store_detail::Source src{&p, STORE_OLD_CAL_ADDR};
    uint16_t sum = 0;
    for (uint16_t i = 0; i < STORE_OLD_CAL_BYTES - 2; ++i) {
        sum = static_cast<uint16_t>(sum + store_detail::get8(src) + 1);
    }
    if (store_detail::get16(src) != sum) {
        return false;
    }
    src.addr = STORE_OLD_CAL_ADDR;
    if (store_detail::get16(src) != STORE_OLD_CAL_MAGIC) {
        return false;
    }
    LineCalibration c;
    store_detail::getCalibration(src, c);
    if (lineCalibrationUsable(c) == 0) {
        return false;
    }
    cal = c;
    return true;
}

// ---- Saving
// -----------------------------------------------------------------------------

namespace store_detail
{

// Writes a block with `encode` (a function of the sink returning the CRC), then reads it back, up
// to STORE_WRITE_TRIES times. `written` (if not null) gains the bytes that needed a write.
template <typename Encode>
inline bool saveBlock(const EepromPort &p, uint16_t addr, uint16_t payload, StoreBlock id,
                      uint16_t *written, Encode encode)
{
    for (uint8_t tries = 0; tries < STORE_WRITE_TRIES; ++tries) {
        StoreSink s = storeSink(p, addr, id);
        const uint16_t crc = encode(s);
        if (written != nullptr) {
            *written = static_cast<uint16_t>(*written + s.written);
        }
        eepromWaitReady(p);
        if (blockIs(p, addr, payload, id, crc)) {
            return true;
        }
    }
    return false;
}

} // namespace store_detail

inline bool storeSaveHeader(const EepromPort &p, uint16_t *written = nullptr)
{
    return store_detail::saveBlock(p, STORE_HEADER_ADDR, STORE_HEADER_PAYLOAD, StoreBlock::Header,
                                   written, [](StoreSink &s) { return storeEncodeHeader(s); });
}

inline bool storeSaveMapA(const EepromPort &p, const StoreMapA &m, const StoredMarker &marker,
                          uint16_t *written = nullptr)
{
    return store_detail::saveBlock(
        p, STORE_MAP_A_ADDR, STORE_MAP_A_PAYLOAD, StoreBlock::MapA, written,
        [&m, &marker](StoreSink &s) { return storeEncodeMapA(s, m, marker); });
}

// Map B into `slot` (0 or 1) as save number `seq`.
inline bool storeSaveMapB(const EepromPort &p, uint8_t slot, uint16_t seq, const StoreMapB &m,
                          const StoredRun &run, uint16_t *written = nullptr)
{
    return store_detail::saveBlock(
        p, STORE_MAP_B_ADDR[slot], STORE_MAP_B_PAYLOAD, storeMapBId(slot), written,
        [seq, &m, &run](StoreSink &s) { return storeEncodeMapB(s, seq, m, run); });
}

inline bool storeSaveLine(const EepromPort &p, const LineProfile &line, uint16_t *written = nullptr)
{
    return store_detail::saveBlock(p, STORE_LINE_ADDR, STORE_LINE_PAYLOAD, StoreBlock::Line,
                                   written,
                                   [&line](StoreSink &s) { return storeEncodeLine(s, line); });
}

// Makes both map B slots unreadable: a map B must not outlive the map A it was explored beside (a
// fresh map A paired with an old map B would give the stored-path run a Section A and a Section B
// that were never one course). Each good slot has its stored CRC's low byte inverted, which no CRC
// check passes; the rest of the block is left as it was. Waits for the chip, then reads both slots
// back: false if either still reads good.
inline bool storeInvalidateMapB(const EepromPort &p, uint16_t *written = nullptr)
{
    bool ok = true;
    for (uint8_t slot = 0; slot < 2; ++slot) {
        const StoreBlock id = storeMapBId(slot);
        if (!store_detail::blockGood(p, STORE_MAP_B_ADDR[slot], STORE_MAP_B_PAYLOAD, id)) {
            continue; // nothing to pair with
        }
        const uint16_t crcAddr =
            static_cast<uint16_t>(STORE_MAP_B_ADDR[slot] + STORE_MAP_B_PAYLOAD);
        eepromWaitReady(p); // a read is made only after the last write has finished
        const uint8_t crcLow = p.read(p.ctx, crcAddr);
        if (eepromUpdate(p, crcAddr, static_cast<uint8_t>(~crcLow)) && written != nullptr) {
            *written = static_cast<uint16_t>(*written + 1);
        }
        eepromWaitReady(p);
        ok = ok && !store_detail::blockGood(p, STORE_MAP_B_ADDR[slot], STORE_MAP_B_PAYLOAD, id);
    }
    return ok;
}

// The header and the calibration, each read back. Once both read back right the old record is
// retired (its magic cleared), so a calibration lost later is seen as none, not replaced by an
// older one. At boot (the move from the old record) and for the bench's `save`.
inline bool storeSaveCalibration(const EepromPort &p, const LineCalibration &cal,
                                 uint16_t *written = nullptr)
{
    if (!storeSaveHeader(p, written) ||
        !store_detail::saveBlock(p, STORE_CAL_ADDR, STORE_CAL_PAYLOAD, StoreBlock::Calibration,
                                 written,
                                 [&cal](StoreSink &s) { return storeEncodeCalibration(s, cal); })) {
        return false;
    }
    eepromUpdate(p, STORE_OLD_CAL_ADDR, 0x00);
    eepromUpdate(p, STORE_OLD_CAL_ADDR + 1, 0x00);
    eepromWaitReady(p);
    return true;
}

// The calibration at boot: the stored block, else the old record moved into the layout and then
// retired. `migrated` says the move was made and read back; a move cut short leaves the old record
// for the next boot to try again.
inline bool storeLoadCalibration(const EepromPort &p, LineCalibration &cal, bool &migrated)
{
    migrated = false;
    if (storeReadCalibration(p, cal)) {
        return true;
    }
    if (!storeReadOldCalibration(p, cal)) {
        return false;
    }
    migrated = storeSaveCalibration(p, cal);
    return true; // the old record is good even if the move failed: the next boot tries again
}
