// ============================================================================
//  test_run_save.cpp  --  when the run saves its maps (mission/RunSave.h), and into which slot.
// ============================================================================

#include <stdio.h>
#include <string.h>
#include <unity.h>

#include "../../support/FakeEeprom.h"
#include "../../support/MapCompare.h"
#include "mission/RunSave.h"

void setUp(void) {}
void tearDown(void) {}

// A mission standing on Section B's finish, just told.
static void atFinish(MissionManager &ms)
{
    missionReset(ms);
    ms.stage = RunStage::Running;
    ms.part = Part::BProve;
    ms.sectionB.finishKnown = true;
    ms.sectionB.finish = 150;
    for (uint16_t i = 0; i < StoreMapB::kCells; i += 3) {
        ms.exploreB.map.cell[i] = static_cast<uint8_t>(i * 7);
    }
    maze::markVisited(ms.exploreB.map, StoreMapB::kStart);
    // A checked way from the entry tile to the finish, as the drive there leaves.
    for (uint16_t i = StoreMapB::kStart; i < ms.sectionB.finish; ++i) {
        maze::markOpen(ms.exploreB.map, i, maze::Dir::East);
    }
}

// A mission that has found the way out of Section A's marker tile, standing in `part` (running, or
// done when `done`): what AExplore leaves, with the proof's length from AProve.
static void inSectionA(MissionManager &ms, Part part, bool done)
{
    missionReset(ms);
    ms.stage = done ? RunStage::Done : RunStage::Running;
    ms.part = part;
    ms.explore.map.cell[3] = 0x9A;
    ms.explore.map.cell[20] = 0x15;
    ms.marker.tileKnown = true;
    ms.marker.tile = 5;
    ms.marker.exitKnown = true;
    ms.marker.exitDir = maze::Dir::West;
    ms.proveA.proved = 7;
}

// A save as at the start of an exploring run: armed, knowing what the EEPROM holds.
static void arm(RunSave &rs, FakeEeprom &e)
{
    runSaveInit(rs, e.port(), storeCheck(e.port()));
    runSaveArm(rs, true);
}

// The caller's part: after a tick, if a save is due, make it (the robot is standing still).
static bool saveIfDue(RunSave &rs, MissionManager &ms)
{
    runSaveTick(rs, ms);
    return runSaveDue(rs) && runSaveNow(rs, ms);
}

// One whole run's only save.
static bool saveInANewRun(FakeEeprom &e, MissionManager &ms)
{
    RunSave rs;
    arm(rs, e);
    return saveIfDue(rs, ms);
}

static void test_nothing_is_saved_unarmed_or_with_no_eeprom()
{
    MissionManager ms;
    atFinish(ms);

    FakeEeprom e;
    RunSave rs;
    runSaveInit(rs, e.port(), storeCheck(e.port()));
    runSaveArm(rs, false); // a speed run
    for (int i = 0; i < 1000; ++i) {
        runSaveTick(rs, ms);
    }
    TEST_ASSERT_FALSE(runSaveDue(rs));
    TEST_ASSERT_EQUAL(0u, e.writes);

    RunSave none; // no EEPROM plugged in
    runSaveArm(none, true);
    runSaveTick(none, ms);
    TEST_ASSERT_FALSE(runSaveDue(none));
}

static void test_the_first_finish_saves_map_b_and_the_finish_only_when_told_to_write()
{
    MissionManager ms;
    atFinish(ms);
    // The line as this run drove it.
    lineProfileRecBegin(ms.lineRec, 0.0f, 10.0f);
    lineProfileRecPut(ms.lineRec, 130.0f, 40.0f);
    FakeEeprom e;
    e.busyCalls = 2;
    RunSave rs;
    arm(rs, e);

    runSaveTick(rs, ms);
    TEST_ASSERT_TRUE(runSaveDue(rs)); // due on the tick the finish was told ...
    TEST_ASSERT_EQUAL(0u, e.writes);  // ... and nothing is written until the caller stops the robot
    TEST_ASSERT_TRUE(runSaveNow(rs, ms));
    TEST_ASSERT_FALSE(runSaveDue(rs));
    TEST_ASSERT_FALSE(runSaveFailed(rs));
    TEST_ASSERT_EQUAL(e.writes, rs.written);
    TEST_ASSERT_EQUAL(0u, e.writesBusy);
    TEST_ASSERT_EQUAL(0u, e.readsBusy);
    TEST_ASSERT_TRUE(e.idles > 0); // the caller's LEDs were served while it waited

    StoreMapA a;
    StoredMarker marker;
    StoreMapB b;
    StoredRun run;
    TEST_ASSERT_FALSE(storeReadMapA(e.port(), a, marker)); // map A is saved where Section A ends
    TEST_ASSERT_TRUE(storeReadMapB(e.port(), b, run));
    TEST_ASSERT_TRUE(sameMap(ms.exploreB.map, b));
    TEST_ASSERT_TRUE(run.finishKnown);
    TEST_ASSERT_EQUAL(150, run.finish);
    TEST_ASSERT_EQUAL(0, run.proved);
    TEST_ASSERT_EQUAL(0, storeCheck(e.port()).mapB);
    LineProfile line;
    TEST_ASSERT_TRUE(storeReadLine(e.port(), line));
    TEST_ASSERT_EQUAL(3, line.count);
    TEST_ASSERT_EQUAL(15, line.heading[2]);
}

// The safe run, ended with no wall to correct, saves the line it drove and leaves the maps. It
// does not replace a kept record with one much longer: it wandered, or lost the line.
static void test_the_safe_run_saves_its_line_and_no_map_it_did_not_correct()
{
    struct Row {
        uint8_t kept; // samples in the record read at the start; 0 = none
        float droveMm;
        uint8_t count; // samples the run recorded
        bool saved;
    };
    const Row rows[] = {
        {0, 200.0f, 4, true},
        {4, 300.0f, 6, true},
        {4, 360.0f, 7, false},
        {20, 200.0f, 4, true},
    };
    for (const Row &r : rows) {
        MissionManager ms;
        atFinish(ms);
        ms.stage = RunStage::Done;
        ms.lineRec.profile.count = r.kept;
        lineProfileRecBegin(ms.lineRec, 0.0f, 0.0f);
        lineProfileRecPut(ms.lineRec, r.droveMm, -20.0f);
        TEST_ASSERT_EQUAL(r.count, ms.lineRec.profile.count);
        FakeEeprom e;
        RunSave rs;
        runSaveInit(rs, e.port(), storeCheck(e.port()));
        runSaveWriteBack(rs, true);
        TEST_ASSERT_EQUAL(r.saved, saveIfDue(rs, ms));
        LineProfile line;
        TEST_ASSERT_EQUAL(r.saved, storeReadLine(e.port(), line));
        const StoreStatus st = storeCheck(e.port());
        TEST_ASSERT_FALSE(st.mapA);
        TEST_ASSERT_EQUAL(-1, st.mapB);
    }
}

// Section A's last part has ended, or has not: the save of map A is due then and only then.
static void test_map_a_is_saved_where_section_a_ends_and_not_before()
{
    struct Row {
        Part part;
        bool done;      // the run ended with this part
        bool exitKnown; // Section A found the way out in this run
        RunStage stage; // overrides, for a fault
        bool due;
    };
    const Row rows[] = {
        // AExit begun: AProve (or AExplore, with no AProve in the range) was the last part of A.
        {Part::AExit, false, true, RunStage::Running, true},
        {Part::Line, false, true, RunStage::Running, true},
        // The run ends with Section A.
        {Part::AProve, true, true, RunStage::Done, true},
        {Part::AExplore, true, true, RunStage::Done, true},
        // Not yet: AProve is running, or AExplore has handed over to it.
        {Part::AProve, false, true, RunStage::Running, false},
        {Part::AExplore, false, true, RunStage::Running, false},
        // No way out found in this run (the run began at the line, or on Section B).
        {Part::Line, false, false, RunStage::Running, false},
        {Part::BProve, false, false, RunStage::Running, false},
        // A fault is no end.
        {Part::AExit, false, true, RunStage::Fault, false},
    };
    for (unsigned r = 0; r < sizeof rows / sizeof rows[0]; ++r) {
        MissionManager ms;
        inSectionA(ms, rows[r].part, rows[r].done);
        ms.stage = rows[r].stage;
        ms.marker.exitKnown = rows[r].exitKnown;
        FakeEeprom e;
        RunSave rs;
        arm(rs, e);
        char msg[24];
        snprintf(msg, sizeof msg, "row %u", r);
        runSaveTick(rs, ms);
        TEST_ASSERT_EQUAL_MESSAGE(rows[r].due, runSaveDue(rs), msg);
        TEST_ASSERT_EQUAL_MESSAGE(0u, e.writes, msg); // nothing before the caller has stopped
        if (!rows[r].due) {
            continue;
        }
        TEST_ASSERT_TRUE_MESSAGE(runSaveNow(rs, ms), msg);
        StoreMapA a;
        StoredMarker marker;
        TEST_ASSERT_TRUE_MESSAGE(storeReadMapA(e.port(), a, marker), msg);
        TEST_ASSERT_TRUE_MESSAGE(sameMap(ms.explore.map, a), msg);
        TEST_ASSERT_TRUE_MESSAGE(marker.known && marker.exitKnown, msg);
        TEST_ASSERT_EQUAL_MESSAGE(5, marker.tile, msg);
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(maze::Dir::West), marker.exit, msg);
        TEST_ASSERT_EQUAL_MESSAGE(7, marker.proved, msg);
        // Once.
        for (int i = 0; i < 50; ++i) {
            runSaveTick(rs, ms);
        }
        TEST_ASSERT_FALSE_MESSAGE(runSaveDue(rs), msg);
    }
}

// A fresh map A never pairs with an old map B, whatever byte the power is cut at.
static void test_a_fresh_map_a_never_pairs_with_an_old_map_b()
{
    FakeEeprom base;
    {
        // A run before: map A, then map B twice (both slots good).
        MissionManager ms;
        inSectionA(ms, Part::AExit, false);
        RunSave rs;
        arm(rs, base);
        TEST_ASSERT_TRUE(saveIfDue(rs, ms));
        atFinish(ms);
        for (int i = 0; i < 2; ++i) {
            rs.finishSeen = false;
            rs.proofSeen = false;
            TEST_ASSERT_TRUE(saveIfDue(rs, ms));
            ms.exploreB.map.cell[7] = static_cast<uint8_t>(i + 1);
        }
    }
    const StoreStatus before = storeCheck(base.port());
    TEST_ASSERT_TRUE(before.mapA);
    TEST_ASSERT_TRUE(before.mapB >= 0);

    MissionManager ms;
    inSectionA(ms, Part::AExit, false);
    for (uint16_t i = 0; i < StoreMapA::kCells; ++i) {
        ms.explore.map.cell[i] = static_cast<uint8_t>(i * 5 + 1); // not the stored map A
    }
    StoreMapA old;
    StoredMarker oldMarker;
    TEST_ASSERT_TRUE(storeReadMapA(base.port(), old, oldMarker));

    // How many writes the save takes.
    FakeEeprom probe = base;
    {
        RunSave rs;
        arm(rs, probe);
        TEST_ASSERT_TRUE(saveIfDue(rs, ms));
        TEST_ASSERT_EQUAL(-1, rs.goodSlot); // no good copy of map B is held any more
        TEST_ASSERT_EQUAL(-1, storeCheck(probe.port()).mapB);
    }
    const long total = static_cast<long>(probe.writes - base.writes);
    TEST_ASSERT_TRUE(total > 40);

    int sawOldPair = 0;
    int sawFresh = 0;
    for (long k = 0; k <= total; ++k) {
        FakeEeprom e = base;
        e.writesLeft = k;
        RunSave rs;
        arm(rs, e);
        TEST_ASSERT_EQUAL(k >= total, saveIfDue(rs, ms));
        e.writesLeft = -1;
        StoreMapA a;
        StoredMarker marker;
        const StoreStatus st = storeCheck(e.port());
        if (!st.mapA) {
            continue; // cut in the middle of map A's own write: the only copy is lost, by design
        }
        TEST_ASSERT_TRUE(storeReadMapA(e.port(), a, marker));
        if (sameMap(a, old)) {
            ++sawOldPair; // the old map A: its map B may be there or not
        } else {
            TEST_ASSERT_TRUE(sameMap(a, ms.explore.map));
            TEST_ASSERT_EQUAL_MESSAGE(-1, st.mapB, "a fresh map A with an old map B");
            ++sawFresh;
        }
    }
    TEST_ASSERT_TRUE(sawOldPair > 0);
    TEST_ASSERT_TRUE(sawFresh > 0);

    // The map B saved after it starts over: slot 0, sequence 0.
    RunSave rs;
    arm(rs, probe);
    atFinish(ms);
    TEST_ASSERT_TRUE(saveIfDue(rs, ms));
    TEST_ASSERT_EQUAL(0, storeCheck(probe.port()).mapB);
    TEST_ASSERT_EQUAL(0, storeCheck(probe.port()).seqB);
}

// A map B that cannot be made unreadable is a reason not to write the fresh map A over the old one:
// the pair that was stored stays whole.
static void test_a_map_b_that_stays_readable_keeps_the_old_map_a()
{
    FakeEeprom e;
    MissionManager ms;
    inSectionA(ms, Part::AExit, false);
    RunSave rs;
    arm(rs, e);
    TEST_ASSERT_TRUE(saveIfDue(rs, ms));
    atFinish(ms);
    TEST_ASSERT_TRUE(saveIfDue(rs, ms));
    StoreMapA old;
    StoredMarker oldMarker;
    TEST_ASSERT_TRUE(storeReadMapA(e.port(), old, oldMarker));

    // The cell of map B's CRC does not take the write: it stays good.
    e.lostAddr = STORE_MAP_B_ADDR[0] + STORE_MAP_B_PAYLOAD;
    e.lostWrites = 1000;
    MissionManager next;
    inSectionA(next, Part::AExit, false);
    next.explore.map.cell[40] = 0x33;
    RunSave again;
    arm(again, e);
    TEST_ASSERT_FALSE(saveIfDue(again, next));
    TEST_ASSERT_TRUE(runSaveFailed(again));
    StoreMapA after;
    StoredMarker markerAfter;
    TEST_ASSERT_TRUE(storeReadMapA(e.port(), after, markerAfter));
    TEST_ASSERT_TRUE(sameMap(old, after));
    TEST_ASSERT_EQUAL(0, storeCheck(e.port()).mapB);
}

static void test_a_run_that_skipped_section_a_keeps_the_stored_map_a()
{
    FakeEeprom e;
    {
        MissionManager ms;
        inSectionA(ms, Part::AExit, false);
        TEST_ASSERT_TRUE(saveInANewRun(e, ms));
    }
    StoreMapA before;
    StoredMarker markerBefore;
    TEST_ASSERT_TRUE(storeReadMapA(e.port(), before, markerBefore));

    // A run that began on Section B's entry tile: it saves map B and leaves map A as it is.
    MissionManager ms;
    atFinish(ms);
    RunSave rs;
    arm(rs, e);
    TEST_ASSERT_TRUE(saveIfDue(rs, ms));
    StoreMapA after;
    StoredMarker markerAfter;
    TEST_ASSERT_TRUE(storeReadMapA(e.port(), after, markerAfter));
    TEST_ASSERT_TRUE(sameMap(before, after));
    TEST_ASSERT_EQUAL(markerBefore.tile, markerAfter.tile);
    TEST_ASSERT_EQUAL(markerBefore.exit, markerAfter.exit);
    TEST_ASSERT_EQUAL(0, storeCheck(e.port()).mapB);
}

static void test_the_end_of_the_proof_saves_again_in_the_other_slot_and_each_event_once()
{
    MissionManager ms;
    atFinish(ms);
    FakeEeprom e;
    RunSave rs;
    arm(rs, e);

    TEST_ASSERT_TRUE(saveIfDue(rs, ms));
    StoreMapB b;
    StoredRun run;
    TEST_ASSERT_TRUE(storeReadMapB(e.port(), b, run));
    TEST_ASSERT_EQUAL(0, run.proved);
    const uint32_t afterFirst = e.writes;

    // The proof goes on and ends: the map has changed and the path is proved.
    ms.exploreB.map.cell[10] = 0x55;
    for (int i = 0; i < 100; ++i) {
        TEST_ASSERT_FALSE(saveIfDue(rs, ms)); // not yet: the proof is still running
    }
    ms.stage = RunStage::Done;
    ms.sectionB.proved = 23;
    TEST_ASSERT_TRUE(saveIfDue(rs, ms));

    TEST_ASSERT_FALSE(runSaveFailed(rs));
    const StoreStatus st = storeCheck(e.port());
    TEST_ASSERT_EQUAL(1, st.mapB);
    TEST_ASSERT_EQUAL(1, st.seqB);
    TEST_ASSERT_TRUE(storeReadMapB(e.port(), b, run));
    TEST_ASSERT_TRUE(sameMap(ms.exploreB.map, b));
    TEST_ASSERT_EQUAL(23, run.proved);

    // A proof whose looks have left no way to the finish: the copy saved before it stays.
    RunSave again;
    arm(again, e);
    ms.stage = RunStage::Running;
    TEST_ASSERT_TRUE(saveIfDue(again, ms)); // at the finish
    maze::markWall(ms.exploreB.map, StoreMapB::kStart, maze::Dir::East);
    ms.stage = RunStage::Done;
    TEST_ASSERT_FALSE(saveIfDue(again, ms));

    // Each event saves once.
    const uint32_t afterSecond = e.writes;
    TEST_ASSERT_TRUE(afterSecond > afterFirst);
    for (int i = 0; i < 100; ++i) {
        TEST_ASSERT_FALSE(saveIfDue(rs, ms));
    }
    TEST_ASSERT_EQUAL(afterSecond, e.writes);
}

static void test_a_save_goes_to_the_slot_that_does_not_hold_the_newest_copy_from_boot()
{
    FakeEeprom e;
    // Two earlier runs: slot 0 then slot 1.
    for (int runNo = 0; runNo < 2; ++runNo) {
        MissionManager ms;
        atFinish(ms);
        TEST_ASSERT_TRUE(saveInANewRun(e, ms));
    }
    StoreStatus st = storeCheck(e.port());
    TEST_ASSERT_EQUAL(1, st.mapB);
    TEST_ASSERT_EQUAL(1, st.seqB);

    MissionManager ms;
    atFinish(ms);
    RunSave rs;
    arm(rs, e);
    TEST_ASSERT_TRUE(saveIfDue(rs, ms));
    st = storeCheck(e.port());
    TEST_ASSERT_EQUAL(0, st.mapB);
    TEST_ASSERT_EQUAL(2, st.seqB);
}

static void test_a_failed_save_is_reported_and_the_good_slot_is_not_given_up()
{
    FakeEeprom e;
    {
        MissionManager ms;
        atFinish(ms);
        TEST_ASSERT_TRUE(saveInANewRun(e, ms));
    }
    MissionManager ms;
    atFinish(ms);
    RunSave rs;
    arm(rs, e);
    e.writesLeft = 0; // nothing reaches the chip
    TEST_ASSERT_FALSE(saveIfDue(rs, ms));
    TEST_ASSERT_TRUE(runSaveFailed(rs));
    TEST_ASSERT_EQUAL(0, rs.goodSlot);
    TEST_ASSERT_EQUAL(0, storeCheck(e.port()).mapB); // the one before is still there

    // The save after the proof goes to the same slot again, and succeeds.
    e.writesLeft = -1;
    ms.stage = RunStage::Done;
    TEST_ASSERT_TRUE(saveIfDue(rs, ms));
    TEST_ASSERT_FALSE(runSaveFailed(rs));
    TEST_ASSERT_EQUAL(1, storeCheck(e.port()).mapB);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_nothing_is_saved_unarmed_or_with_no_eeprom);
    RUN_TEST(test_the_first_finish_saves_map_b_and_the_finish_only_when_told_to_write);
    RUN_TEST(test_the_safe_run_saves_its_line_and_no_map_it_did_not_correct);
    RUN_TEST(test_map_a_is_saved_where_section_a_ends_and_not_before);
    RUN_TEST(test_a_fresh_map_a_never_pairs_with_an_old_map_b);
    RUN_TEST(test_a_map_b_that_stays_readable_keeps_the_old_map_a);
    RUN_TEST(test_a_run_that_skipped_section_a_keeps_the_stored_map_a);
    RUN_TEST(test_the_end_of_the_proof_saves_again_in_the_other_slot_and_each_event_once);
    RUN_TEST(test_a_save_goes_to_the_slot_that_does_not_hold_the_newest_copy_from_boot);
    RUN_TEST(test_a_failed_save_is_reported_and_the_good_slot_is_not_given_up);
    return UNITY_END();
}
