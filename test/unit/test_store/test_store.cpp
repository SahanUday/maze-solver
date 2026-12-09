// ============================================================================
//  test_store.cpp  --  the EEPROM layout (store/MapStore.h) on a fake EEPROM: load, save, old
//  calibration, power cuts and read-back.
// ============================================================================

#include <stdio.h>
#include <initializer_list>
#include <string.h>
#include <unity.h>

#include "../../support/FakeEeprom.h"
#include "../../support/MapCompare.h"
#include "store/MapStore.h"

void setUp(void) {}
void tearDown(void) {}

// ---- Helpers
// ---------------------------------------------------------------------------------------

static uint32_t g_rng = 1;
static uint8_t rnd()
{
    g_rng = g_rng * 1103515245u + 12345u;
    return static_cast<uint8_t>(g_rng >> 16);
}

static LineCalibration someCalibration(uint16_t k)
{
    LineCalibration c;
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        c.white[ch] = static_cast<uint16_t>(60 + ch + k);
        c.black[ch] = static_cast<uint16_t>(900 - ch + k);
        c.scale[ch] = 0x00012345u * (ch + 1) + k; // every byte of a uint32_t in use
    }
    return c;
}

static bool sameCalibration(const LineCalibration &a, const LineCalibration &b)
{
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        if (a.white[ch] != b.white[ch] || a.black[ch] != b.black[ch] ||
            a.scale[ch] != b.scale[ch]) {
            return false;
        }
    }
    return true;
}

template <uint8_t N> static void randomMap(maze::ExplorerT<N> &m)
{
    maze::explorerInit(m);
    for (uint16_t i = 0; i < maze::ExplorerT<N>::kCells; ++i) {
        m.cell[i] = rnd();
    }
    for (uint16_t i = 0; i < sizeof m.visited; ++i) {
        m.visited[i] = rnd();
    }
}

// A save as the run makes one: the header, map A (optional) and map B in `slot`. True if every
// block read back.
static bool saveAll(const EepromPort &p, const StoreMapA *a, uint8_t slot, uint16_t seq,
                    const StoreMapB &b, const StoredRun &run,
                    const StoredMarker &marker = StoredMarker{})
{
    bool ok = storeSaveHeader(p);
    if (ok && a != nullptr) {
        ok = storeSaveMapA(p, *a, marker);
    }
    return ok && storeSaveMapB(p, slot, seq, b, run);
}

// Every block of the layout written and good: calibration, map A, map B in slot 0.
struct Filled {
    FakeEeprom e;
    LineCalibration cal = someCalibration(0);
    StoreMapA a;
    StoredMarker marker;
    StoreMapB b;
    StoredRun run;

    Filled()
    {
        randomMap(a);
        randomMap(b);
        marker.known = true;
        marker.tile = 23;
        marker.exitKnown = true;
        marker.exit = 3;
        marker.proved = 0x0123;
        run.finishKnown = true;
        run.finish = 0x0123;
        run.proved = 17;
        const EepromPort p = e.port();
        TEST_ASSERT_TRUE(storeSaveCalibration(p, cal));
        TEST_ASSERT_TRUE(saveAll(p, &a, 0, 5, b, run, marker));
    }
};

// The header of layout `version`, with a CRC that is right for it.
static void writeHeaderOfVersion(FakeEeprom &e, uint8_t version)
{
    uint16_t crc =
        storeCrcByte(storeCrcByte(0xFFFFu, version), static_cast<uint8_t>(StoreBlock::Header));
    const uint8_t payload[3] = {static_cast<uint8_t>(STORE_MAGIC),
                                static_cast<uint8_t>(STORE_MAGIC >> 8), version};
    for (uint8_t i = 0; i < 3; ++i) {
        e.mem[STORE_HEADER_ADDR + i] = payload[i];
        crc = storeCrcByte(crc, payload[i]);
    }
    e.mem[STORE_HEADER_ADDR + 3] = static_cast<uint8_t>(crc);
    e.mem[STORE_HEADER_ADDR + 4] = static_cast<uint8_t>(crc >> 8);
}

// Re-seal a block's CRC as format `format` of it would have been sealed.
static void resealAsFormat(FakeEeprom &e, uint16_t addr, uint16_t payload, StoreBlock id,
                           uint8_t format)
{
    uint16_t crc = storeCrcByte(storeCrcByte(0xFFFFu, format), static_cast<uint8_t>(id));
    for (uint16_t i = 0; i < payload; ++i) {
        crc = storeCrcByte(crc, e.mem[addr + i]);
    }
    e.mem[addr + payload] = static_cast<uint8_t>(crc);
    e.mem[addr + payload + 1] = static_cast<uint8_t>(crc >> 8);
}

// The old firmware's record at address 0, byte by byte as the AVR laid it out (no padding).
static void writeOldRecord(FakeEeprom &e, const LineCalibration &cal)
{
    uint8_t *m = e.mem;
    uint16_t i = 0;
    m[i++] = static_cast<uint8_t>(STORE_OLD_CAL_MAGIC);
    m[i++] = static_cast<uint8_t>(STORE_OLD_CAL_MAGIC >> 8);
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        m[i++] = static_cast<uint8_t>(cal.white[ch]);
        m[i++] = static_cast<uint8_t>(cal.white[ch] >> 8);
    }
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        m[i++] = static_cast<uint8_t>(cal.black[ch]);
        m[i++] = static_cast<uint8_t>(cal.black[ch] >> 8);
    }
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        for (uint8_t b = 0; b < 4; ++b) {
            m[i++] = static_cast<uint8_t>(cal.scale[ch] >> (8 * b));
        }
    }
    uint16_t sum = 0;
    for (uint16_t k = 0; k < i; ++k) {
        sum = static_cast<uint16_t>(sum + m[k] + 1);
    }
    m[i++] = static_cast<uint8_t>(sum);
    m[i++] = static_cast<uint8_t>(sum >> 8);
    TEST_ASSERT_EQUAL(STORE_OLD_CAL_BYTES, i);
}

// ---- Tests
// -----------------------------------------------------------------------------------------

static void test_the_crc_is_crc16_ccitt_false()
{
    uint16_t crc = 0xFFFFu;
    for (const char *c = "123456789"; *c != '\0'; ++c) {
        crc = storeCrcByte(crc, static_cast<uint8_t>(*c));
    }
    TEST_ASSERT_EQUAL_HEX16(0x29B1, crc);
}

// Each CRC covers format, id and payload, computed here independently. Map A is format 3.
static void test_each_block_crc_covers_its_format_its_id_and_the_payload()
{
    g_rng = 9;
    Filled f;
    struct Row {
        uint16_t addr, payload;
        uint8_t id, format;
    };
    const Row rows[] = {
        {STORE_HEADER_ADDR, STORE_HEADER_PAYLOAD, 1, 1},
        {STORE_CAL_ADDR, STORE_CAL_PAYLOAD, 2, 1},
        {STORE_MAP_A_ADDR, STORE_MAP_A_PAYLOAD, 3, 3},
        {STORE_MAP_B_ADDR[0], STORE_MAP_B_PAYLOAD, 4, 1},
    };
    for (const Row &r : rows) {
        uint16_t crc = 0xFFFFu;
        crc = storeCrcByte(crc, r.format);
        crc = storeCrcByte(crc, r.id);
        for (uint16_t i = 0; i < r.payload; ++i) {
            crc = storeCrcByte(crc, f.e.mem[r.addr + i]);
        }
        TEST_ASSERT_EQUAL_HEX8(static_cast<uint8_t>(crc), f.e.mem[r.addr + r.payload]);
        TEST_ASSERT_EQUAL_HEX8(static_cast<uint8_t>(crc >> 8), f.e.mem[r.addr + r.payload + 1]);
    }
    TEST_ASSERT_EQUAL_HEX8(0x01, f.e.mem[STORE_HEADER_ADDR + 2]); // the layout version
}

static void test_the_layout_leaves_the_old_record_alone_and_fits_the_eeprom()
{
    TEST_ASSERT_EQUAL(68, STORE_OLD_CAL_BYTES);
    TEST_ASSERT_TRUE(STORE_HEADER_ADDR >= STORE_OLD_CAL_BYTES);
    TEST_ASSERT_TRUE(STORE_END <= EEPROM_BYTES);
    TEST_ASSERT_EQUAL(66, STORE_CAL_BYTES);
    TEST_ASSERT_EQUAL(64, STORE_MAP_A_BYTES);
    TEST_ASSERT_EQUAL(335, STORE_MAP_B_BYTES);
    // Map A fills the room before map B: any more in it moves map B.
    TEST_ASSERT_EQUAL(STORE_MAP_B_ADDR[0], STORE_MAP_A_ADDR + STORE_MAP_A_BYTES);
}

// What a load accepts after one thing has been done to a full, good EEPROM.
enum class Damage {
    None,
    Blank,
    AllZero,
    HeaderByte,
    HeaderOfOldVersion,
    CalibrationByte,
    CalibrationCrc,
    CalibrationOfOldFormat,
    MapAOfOldFormat,
    MapAOfFormat1,
    MapAOfFormat2,
    MapBOfOldFormat,
    MapAByte,
    MapAMarkerByte,
    MapBByte,
    MapBCopiedToOtherSlot,
    MapBSlotLastByte,
};

static void test_a_load_refuses_blank_damaged_and_old_version_data()
{
    struct Row {
        Damage damage;
        bool header, cal, mapA;
        int8_t mapB;
    };
    const Row rows[] = {
        {Damage::None, true, true, true, 0},
        {Damage::Blank, false, false, false, -1},
        {Damage::AllZero, false, false, false, -1},
        {Damage::HeaderByte, false, false, false, -1},
        {Damage::HeaderOfOldVersion, false, false, false, -1},
        {Damage::CalibrationByte, true, false, true, 0},
        {Damage::CalibrationCrc, true, false, true, 0},
        {Damage::CalibrationOfOldFormat, true, false, true, 0},
        // A new format of one block costs that block only: the others still load.
        {Damage::MapAOfOldFormat, true, true, false, 0},
        {Damage::MapBOfOldFormat, true, true, true, -1},
        {Damage::MapAOfFormat1, true, true, false, 0},
        {Damage::MapAOfFormat2, true, true, false, 0},
        {Damage::MapAByte, true, true, false, 0},
        {Damage::MapAMarkerByte, true, true, false, 0},
        {Damage::MapBByte, true, true, true, -1},
        {Damage::MapBCopiedToOtherSlot, true, true, true, 0},
        {Damage::MapBSlotLastByte, true, true, true, -1},
    };
    for (unsigned r = 0; r < sizeof rows / sizeof rows[0]; ++r) {
        Filled f;
        uint8_t *m = f.e.mem;
        switch (rows[r].damage) {
            case Damage::None:
                break;
            case Damage::Blank:
                memset(m, 0xFF, EEPROM_BYTES);
                break;
            case Damage::AllZero:
                memset(m, 0x00, EEPROM_BYTES);
                break;
            case Damage::HeaderByte:
                m[STORE_HEADER_ADDR + 2] ^= 0x01;
                break;
            case Damage::HeaderOfOldVersion:
                writeHeaderOfVersion(f.e, STORE_LAYOUT_VERSION - 1);
                break;
            case Damage::CalibrationByte:
                m[STORE_CAL_ADDR + 40] ^= 0x80;
                break;
            case Damage::CalibrationCrc:
                m[STORE_CAL_ADDR + STORE_CAL_PAYLOAD + 1] ^= 0x01;
                break;
            case Damage::CalibrationOfOldFormat:
                resealAsFormat(f.e, STORE_CAL_ADDR, STORE_CAL_PAYLOAD, StoreBlock::Calibration,
                               STORE_CAL_FORMAT - 1);
                break;
            case Damage::MapAOfOldFormat:
                resealAsFormat(f.e, STORE_MAP_A_ADDR, STORE_MAP_A_PAYLOAD, StoreBlock::MapA,
                               STORE_MAP_A_FORMAT + 1);
                break;
            case Damage::MapBOfOldFormat:
                resealAsFormat(f.e, STORE_MAP_B_ADDR[0], STORE_MAP_B_PAYLOAD, StoreBlock::MapB0,
                               STORE_MAP_B_FORMAT - 1);
                break;
            case Damage::MapAOfFormat1:
                // The record the first firmware with this layout wrote: no marker, sealed as
                // format 1, its CRC where the marker now is.
                resealAsFormat(f.e, STORE_MAP_A_ADDR, STORE_MAP_A_PAYLOAD - STORE_MARKER_PAYLOAD,
                               StoreBlock::MapA, 1);
                break;
            case Damage::MapAOfFormat2:
                // The record that had the marker's tile only (known, tile): sealed as format 2, its
                // CRC where the way out and the proved length now are.
                resealAsFormat(f.e, STORE_MAP_A_ADDR, STORE_MAP_A_PAYLOAD - 4, StoreBlock::MapA, 2);
                break;
            case Damage::MapAMarkerByte:
                m[STORE_MAP_A_ADDR + STORE_MAP_A_PAYLOAD - 1] ^= 0x01;
                break;
            case Damage::MapAByte:
                m[STORE_MAP_A_ADDR + 10] ^= 0x10;
                break;
            case Damage::MapBByte:
                m[STORE_MAP_B_ADDR[0] + 200] ^= 0x04;
                break;
            case Damage::MapBCopiedToOtherSlot:
                // A slot's bytes at the other slot's address are not a good copy there.
                memcpy(&m[STORE_MAP_B_ADDR[1]], &m[STORE_MAP_B_ADDR[0]], STORE_MAP_B_BYTES);
                break;
            case Damage::MapBSlotLastByte:
                m[STORE_MAP_B_ADDR[0] + STORE_MAP_B_BYTES - 1] ^= 0xFF;
                break;
        }
        const StoreStatus st = storeCheck(f.e.port());
        char msg[24];
        snprintf(msg, sizeof msg, "row %u", r);
        TEST_ASSERT_EQUAL_MESSAGE(rows[r].header, st.header, msg);
        TEST_ASSERT_EQUAL_MESSAGE(rows[r].cal, st.calibration, msg);
        TEST_ASSERT_EQUAL_MESSAGE(rows[r].mapA, st.mapA, msg);
        TEST_ASSERT_EQUAL_MESSAGE(rows[r].mapB, st.mapB, msg);

        // The reads agree with the check and touch nothing they refuse.
        LineCalibration cal = someCalibration(99);
        StoreMapA a;
        StoredMarker marker;
        StoreMapB b;
        StoredRun run;
        TEST_ASSERT_EQUAL_MESSAGE(rows[r].cal, storeReadCalibration(f.e.port(), cal), msg);
        if (!rows[r].cal) {
            TEST_ASSERT_TRUE_MESSAGE(sameCalibration(cal, someCalibration(99)), msg);
        }
        TEST_ASSERT_EQUAL_MESSAGE(rows[r].mapA, storeReadMapA(f.e.port(), a, marker), msg);
        TEST_ASSERT_EQUAL_MESSAGE(rows[r].mapB >= 0, storeReadMapB(f.e.port(), b, run), msg);
    }
}

static void test_saved_blocks_load_back_identical()
{
    for (uint32_t seed = 1; seed <= 5; ++seed) {
        g_rng = seed;
        Filled f;
        const EepromPort p = f.e.port();
        LineCalibration cal;
        StoreMapA a;
        StoredMarker marker;
        StoreMapB b;
        StoredRun run;
        TEST_ASSERT_TRUE(storeReadCalibration(p, cal));
        TEST_ASSERT_TRUE(sameCalibration(f.cal, cal));
        TEST_ASSERT_TRUE(storeReadMapA(p, a, marker));
        TEST_ASSERT_TRUE(sameMap(f.a, a));
        TEST_ASSERT_TRUE(marker.known);
        TEST_ASSERT_EQUAL(f.marker.tile, marker.tile);
        TEST_ASSERT_TRUE(marker.exitKnown);
        TEST_ASSERT_EQUAL(f.marker.exit, marker.exit);
        TEST_ASSERT_EQUAL(f.marker.proved, marker.proved);
        TEST_ASSERT_TRUE(storeReadMapB(p, b, run));
        TEST_ASSERT_TRUE(sameMap(f.b, b));
        TEST_ASSERT_TRUE(run.finishKnown);
        TEST_ASSERT_EQUAL(f.run.finish, run.finish);
        TEST_ASSERT_EQUAL(f.run.proved, run.proved);
        // A loaded map starts as a new one: on its start tile, facing North.
        TEST_ASSERT_EQUAL(StoreMapB::kStart, b.pos);
        TEST_ASSERT_EQUAL(static_cast<int>(maze::Dir::North), static_cast<int>(b.heading));

        // The line, beside the maps: none until saved, then back as it went, and a damaged one is
        // refused without touching what it would have read into.
        LineProfile line;
        line.count = 41;
        for (uint8_t i = 0; i < LINE_PROFILE_MAX; ++i) {
            line.heading[i] = static_cast<int8_t>(rnd());
        }
        LineProfile back;
        TEST_ASSERT_FALSE(storeCheck(p).line);
        TEST_ASSERT_FALSE(storeReadLine(p, back));
        TEST_ASSERT_TRUE(storeSaveLine(p, line));
        TEST_ASSERT_TRUE(storeCheck(p).line);
        TEST_ASSERT_TRUE(storeReadLine(p, back));
        TEST_ASSERT_EQUAL(line.count, back.count);
        TEST_ASSERT_EQUAL_INT8_ARRAY(line.heading, back.heading, LINE_PROFILE_MAX);
        f.e.mem[STORE_LINE_ADDR + 7] ^= 0x01;
        back.count = 3;
        TEST_ASSERT_FALSE(storeReadLine(p, back));
        TEST_ASSERT_EQUAL(3, back.count);
        // ... and the maps beside it are as they were.
        TEST_ASSERT_TRUE(storeReadMapB(p, b, run));
        TEST_ASSERT_TRUE(sameMap(f.b, b));
    }
}

static void test_values_are_stored_low_byte_first_whatever_the_host()
{
    FakeEeprom e;
    LineCalibration cal = someCalibration(0);
    cal.white[0] = 0x1234;
    cal.scale[0] = 0xA1B2C3D4u;
    TEST_ASSERT_TRUE(storeSaveCalibration(e.port(), cal));
    TEST_ASSERT_EQUAL_HEX8(0x34, e.mem[STORE_CAL_ADDR + 0]);
    TEST_ASSERT_EQUAL_HEX8(0x12, e.mem[STORE_CAL_ADDR + 1]);
    const uint16_t scale0 = STORE_CAL_ADDR + 2 * IR_CHANNEL_COUNT * 2;
    TEST_ASSERT_EQUAL_HEX8(0xD4, e.mem[scale0 + 0]);
    TEST_ASSERT_EQUAL_HEX8(0xC3, e.mem[scale0 + 1]);
    TEST_ASSERT_EQUAL_HEX8(0xB2, e.mem[scale0 + 2]);
    TEST_ASSERT_EQUAL_HEX8(0xA1, e.mem[scale0 + 3]);
    TEST_ASSERT_EQUAL_HEX8(0x53, e.mem[STORE_HEADER_ADDR + 0]); // "MS", low byte first
    TEST_ASSERT_EQUAL_HEX8(0x4D, e.mem[STORE_HEADER_ADDR + 1]);
}

static void test_the_old_calibration_is_moved_into_the_layout_once_and_then_retired()
{
    FakeEeprom e;
    e.busyCalls = 2; // the blocking writes wait for the chip
    const LineCalibration old = someCalibration(7);
    writeOldRecord(e, old);
    uint8_t before[STORE_OLD_CAL_BYTES];
    memcpy(before, e.mem, sizeof before);

    LineCalibration cal;
    bool migrated = false;
    TEST_ASSERT_TRUE(storeLoadCalibration(e.port(), cal, migrated));
    TEST_ASSERT_TRUE(migrated);
    TEST_ASSERT_TRUE(sameCalibration(old, cal));
    TEST_ASSERT_EQUAL(0u, e.writesBusy);
    TEST_ASSERT_EQUAL(0u, e.readsBusy);
    // Retired: its magic cleared, the rest of its bytes as they were.
    TEST_ASSERT_EQUAL_HEX8(0x00, e.mem[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, e.mem[1]);
    TEST_ASSERT_EQUAL_MEMORY(before + 2, e.mem + 2, sizeof before - 2);
    LineCalibration stale;
    TEST_ASSERT_FALSE(storeReadOldCalibration(e.port(), stale));
    LineCalibration moved;
    TEST_ASSERT_TRUE(storeReadCalibration(e.port(), moved));
    TEST_ASSERT_TRUE(sameCalibration(old, moved));

    // The next boot reads the new block and writes nothing.
    const uint32_t writes = e.writes;
    TEST_ASSERT_TRUE(storeLoadCalibration(e.port(), cal, migrated));
    TEST_ASSERT_FALSE(migrated);
    TEST_ASSERT_EQUAL(writes, e.writes);

    // A calibration lost after the move is lost: the old one does not come back in its place.
    e.mem[STORE_CAL_ADDR + 5] ^= 0x01;
    TEST_ASSERT_FALSE(storeLoadCalibration(e.port(), cal, migrated));
}

static void test_a_bad_old_record_is_not_moved_and_nothing_is_written()
{
    enum class Bad { Blank, Byte, Magic, NoChannel };
    for (const Bad bad : {Bad::Blank, Bad::Byte, Bad::Magic, Bad::NoChannel}) {
        FakeEeprom e;
        LineCalibration old = someCalibration(1);
        if (bad == Bad::NoChannel) {
            for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
                old.scale[ch] = 0;
            }
        }
        if (bad != Bad::Blank) {
            writeOldRecord(e, old);
        }
        if (bad == Bad::Byte) {
            e.mem[30] ^= 0x01;
        }
        if (bad == Bad::Magic) {
            // A different magic with a sum that matches it.
            e.mem[0] = static_cast<uint8_t>(e.mem[0] + 1);
            e.mem[STORE_OLD_CAL_BYTES - 2] =
                static_cast<uint8_t>(e.mem[STORE_OLD_CAL_BYTES - 2] + 1);
        }
        LineCalibration cal = someCalibration(50);
        bool migrated = true;
        TEST_ASSERT_FALSE(storeLoadCalibration(e.port(), cal, migrated));
        TEST_ASSERT_FALSE(migrated);
        TEST_ASSERT_EQUAL(0u, e.writes);
        TEST_ASSERT_TRUE(sameCalibration(someCalibration(50), cal));
    }
}

static void test_a_move_cut_by_a_power_off_keeps_the_old_record_for_the_next_boot()
{
    FakeEeprom e;
    const LineCalibration old = someCalibration(4);
    writeOldRecord(e, old);
    e.writesLeft = 20; // the header and part of the calibration
    LineCalibration cal;
    bool migrated = true;
    TEST_ASSERT_TRUE(storeLoadCalibration(e.port(), cal, migrated));
    TEST_ASSERT_FALSE(migrated);
    TEST_ASSERT_TRUE(sameCalibration(old, cal));

    e.writesLeft = -1; // the next boot, with power
    TEST_ASSERT_TRUE(storeLoadCalibration(e.port(), cal, migrated));
    TEST_ASSERT_TRUE(migrated);
    TEST_ASSERT_TRUE(sameCalibration(old, cal));
}

// Power cut after k writes of a save into slot 1, slot 0 holding the one before: whatever k, a
// load gives one of the two maps whole, never a mix.
static void test_a_save_cut_at_any_byte_leaves_the_previous_map_or_the_new_one()
{
    g_rng = 11;
    Filled base;
    StoreMapB next;
    randomMap(next);
    StoredRun nextRun;
    nextRun.finishKnown = true;
    nextRun.finish = 0x0042;
    nextRun.proved = 21;

    // How many writes the whole save takes.
    FakeEeprom probe = base.e;
    TEST_ASSERT_TRUE(saveAll(probe.port(), nullptr, 1, 6, next, nextRun));
    const long total = static_cast<long>(probe.writes - base.e.writes);
    TEST_ASSERT_TRUE(total > 300);

    int sawOld = 0;
    int sawNew = 0;
    for (long k = 0; k <= total; ++k) {
        FakeEeprom e = base.e;
        e.writesLeft = k;
        TEST_ASSERT_EQUAL(k >= total, saveAll(e.port(), nullptr, 1, 6, next, nextRun));
        e.writesLeft = -1;
        StoreMapB b;
        StoredRun run;
        TEST_ASSERT_TRUE(storeReadMapB(e.port(), b, run));
        if (sameMap(b, base.b)) {
            TEST_ASSERT_EQUAL(base.run.proved, run.proved);
            ++sawOld;
        } else {
            TEST_ASSERT_TRUE(sameMap(b, next));
            TEST_ASSERT_EQUAL(nextRun.proved, run.proved);
            ++sawNew;
        }
        // The other blocks are untouched by a save of map B.
        const StoreStatus st = storeCheck(e.port());
        TEST_ASSERT_TRUE(st.calibration);
        TEST_ASSERT_TRUE(st.mapA);
    }
    TEST_ASSERT_EQUAL(total, sawOld);
    TEST_ASSERT_EQUAL(1, sawNew);
}

static void test_the_newest_slot_wins_across_the_sequence_wrap()
{
    struct Row {
        uint16_t seq0, seq1;
        int8_t want;
    };
    const Row rows[] = {{5, 6, 1}, {6, 5, 0}, {65535, 0, 1}, {0, 65535, 0}, {100, 100, 0}};
    for (const Row &r : rows) {
        FakeEeprom e;
        StoreMapB b0;
        StoreMapB b1;
        randomMap(b0);
        randomMap(b1);
        TEST_ASSERT_TRUE(saveAll(e.port(), nullptr, 0, r.seq0, b0, StoredRun{}));
        TEST_ASSERT_TRUE(saveAll(e.port(), nullptr, 1, r.seq1, b1, StoredRun{}));
        const StoreStatus st = storeCheck(e.port());
        TEST_ASSERT_EQUAL(r.want, st.mapB);
        StoreMapB b;
        StoredRun run;
        TEST_ASSERT_TRUE(storeReadMapB(e.port(), b, run));
        TEST_ASSERT_TRUE(sameMap(r.want == 0 ? b0 : b1, b));
    }
}

// Only the good slots of map B are overwritten; a power cut leaves one good and returns false.
static void test_invalidating_map_b_unreadies_both_slots_and_leaves_the_rest()
{
    struct Row {
        bool slot0, slot1;
        uint16_t writes; // one byte of each good slot
    };
    const Row rows[] = {{true, true, 2}, {true, false, 1}, {false, true, 1}, {false, false, 0}};
    for (const Row &r : rows) {
        g_rng = 5;
        Filled f;
        StoreMapB b1;
        randomMap(b1);
        const EepromPort p = f.e.port();
        if (r.slot1) {
            TEST_ASSERT_TRUE(storeSaveMapB(p, 1, 6, b1, StoredRun{}));
        }
        if (!r.slot0) {
            f.e.mem[STORE_MAP_B_ADDR[0] + 20] ^= 0x40; // slot 0 was never good
        }
        uint8_t before[EEPROM_BYTES];
        memcpy(before, f.e.mem, EEPROM_BYTES);
        uint16_t written = 0;
        TEST_ASSERT_TRUE(storeInvalidateMapB(p, &written));
        TEST_ASSERT_EQUAL(r.writes, written);
        const StoreStatus st = storeCheck(p);
        TEST_ASSERT_EQUAL(-1, st.mapB);
        StoreMapB b;
        StoredRun run;
        TEST_ASSERT_FALSE(storeReadMapB(p, b, run));
        TEST_ASSERT_TRUE(st.header && st.calibration && st.mapA);
        // Nothing outside the slots' CRC bytes was written.
        int changed = 0;
        for (uint16_t i = 0; i < EEPROM_BYTES; ++i) {
            changed += before[i] != f.e.mem[i] ? 1 : 0;
        }
        TEST_ASSERT_EQUAL(r.writes, changed);
        // A map B saved afterwards reads back as one.
        TEST_ASSERT_TRUE(storeSaveMapB(p, 0, 0, b1, StoredRun{}));
        TEST_ASSERT_TRUE(storeReadMapB(p, b, run));
        TEST_ASSERT_TRUE(sameMap(b1, b));
    }
    // The power goes before the first write: the slot reads good still, and the call says so.
    g_rng = 5;
    Filled f;
    f.e.writesLeft = 0;
    TEST_ASSERT_FALSE(storeInvalidateMapB(f.e.port()));
    f.e.writesLeft = -1;
    TEST_ASSERT_EQUAL(0, storeCheck(f.e.port()).mapB);
}

// The chip is slow: a save waits for it, never starts a write or a read while the last write is
// busy, calls the idle hook while it waits, and writes only the bytes that differ.
static void test_a_save_waits_for_the_chip_and_writes_only_what_differs()
{
    g_rng = 3;
    FakeEeprom e;
    e.busyCalls = 3; // a write is busy for three calls to ready()
    StoreMapA a;
    StoreMapB b;
    randomMap(a);
    randomMap(b);
    uint16_t written = 0;
    TEST_ASSERT_TRUE(storeSaveHeader(e.port(), &written));
    TEST_ASSERT_TRUE(storeSaveMapA(e.port(), a, StoredMarker{}, &written));
    TEST_ASSERT_TRUE(storeSaveMapB(e.port(), 0, 0, b, StoredRun{}, &written));
    TEST_ASSERT_EQUAL(0u, e.writesBusy);
    TEST_ASSERT_EQUAL(0u, e.readsBusy);
    TEST_ASSERT_EQUAL(e.writes, written);
    TEST_ASSERT_TRUE(e.idles >= 3 * e.writes); // idle was called for every wait

    // Saved again unchanged: nothing is written, and it reads back.
    written = 0;
    TEST_ASSERT_TRUE(storeSaveMapA(e.port(), a, StoredMarker{}, &written));
    TEST_ASSERT_TRUE(storeSaveMapB(e.port(), 0, 0, b, StoredRun{}, &written));
    TEST_ASSERT_EQUAL(0u, written);
}

// A block that does not read back is written once more; a second miss fails the save. A write that
// never reached the chip must not read back as the older good copy that was there before.
static void test_a_block_is_written_again_once_if_it_does_not_read_back()
{
    g_rng = 5;
    Filled f;
    StoreMapB next;
    randomMap(next);
    next.cell[98] = static_cast<uint8_t>(f.b.cell[98] ^ 0xFF); // the byte at +100 must differ
    StoredRun run;
    run.proved = 9;
    struct Row {
        uint32_t lost; // writes to one byte of slot 0 lost
        bool ok;
    };
    const Row rows[] = {{0, true}, {1, true}, {2, false}, {1000, false}};
    for (const Row &r : rows) {
        FakeEeprom e = f.e;
        e.lostAddr = STORE_MAP_B_ADDR[0] + 100;
        e.lostWrites = r.lost;
        uint16_t written = 0;
        TEST_ASSERT_EQUAL(r.ok, storeSaveMapB(e.port(), 0, 6, next, run, &written));
        StoreMapB b;
        StoredRun back;
        if (r.ok) {
            TEST_ASSERT_TRUE(storeReadMapB(e.port(), b, back));
            TEST_ASSERT_TRUE(sameMap(b, next));
            TEST_ASSERT_EQUAL(9, back.proved);
        } else {
            // The slot is a mix of new and old bytes: not a good block, and not the old copy.
            TEST_ASSERT_EQUAL(-1, storeCheck(e.port()).mapB);
        }
    }

    // Nothing reaches the chip at all: the old copy in the slot is still good, but it is not the
    // save, and the save must say so.
    FakeEeprom e = f.e;
    e.writesLeft = 0;
    TEST_ASSERT_FALSE(storeSaveMapB(e.port(), 0, 6, next, run));
    TEST_ASSERT_EQUAL(0, storeCheck(e.port()).mapB);
}

// A calibration saved over an EEPROM that still has the old record (the bench's `save`) retires it,
// but only once the new one has read back right.
static void test_a_new_calibration_retires_the_old_record_only_if_it_reads_back()
{
    for (const bool takes : {true, false}) {
        FakeEeprom e;
        writeOldRecord(e, someCalibration(1));
        if (!takes) {
            e.lostAddr = STORE_CAL_ADDR + 20; // one cell of the new block never takes
            e.lostWrites = 1000;
        }
        TEST_ASSERT_EQUAL(takes, storeSaveCalibration(e.port(), someCalibration(3)));
        LineCalibration cal;
        TEST_ASSERT_EQUAL(!takes, storeReadOldCalibration(e.port(), cal));
        if (takes) {
            bool migrated = true;
            TEST_ASSERT_TRUE(storeLoadCalibration(e.port(), cal, migrated));
            TEST_ASSERT_FALSE(migrated);
            TEST_ASSERT_TRUE(sameCalibration(someCalibration(3), cal));
        } else {
            TEST_ASSERT_TRUE(sameCalibration(someCalibration(1), cal));
        }
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_the_crc_is_crc16_ccitt_false);
    RUN_TEST(test_each_block_crc_covers_its_format_its_id_and_the_payload);
    RUN_TEST(test_the_layout_leaves_the_old_record_alone_and_fits_the_eeprom);
    RUN_TEST(test_a_load_refuses_blank_damaged_and_old_version_data);
    RUN_TEST(test_saved_blocks_load_back_identical);
    RUN_TEST(test_values_are_stored_low_byte_first_whatever_the_host);
    RUN_TEST(test_the_old_calibration_is_moved_into_the_layout_once_and_then_retired);
    RUN_TEST(test_a_bad_old_record_is_not_moved_and_nothing_is_written);
    RUN_TEST(test_a_move_cut_by_a_power_off_keeps_the_old_record_for_the_next_boot);
    RUN_TEST(test_a_save_cut_at_any_byte_leaves_the_previous_map_or_the_new_one);
    RUN_TEST(test_the_newest_slot_wins_across_the_sequence_wrap);
    RUN_TEST(test_invalidating_map_b_unreadies_both_slots_and_leaves_the_rest);
    RUN_TEST(test_a_save_waits_for_the_chip_and_writes_only_what_differs);
    RUN_TEST(test_a_block_is_written_again_once_if_it_does_not_read_back);
    RUN_TEST(test_a_new_calibration_retires_the_old_record_only_if_it_reads_back);
    return UNITY_END();
}
