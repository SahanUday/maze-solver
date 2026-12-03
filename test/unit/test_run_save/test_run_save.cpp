// ============================================================================
//  test_run_save.cpp  --  when the run saves its maps (mission/RunSave.h): at the first finish and
//  after the proof, only when armed, into the slot that does not hold the newest good copy, and
//  never before the caller says the robot stands still (runSaveNow). The mission is set up by hand;
//  the whole run is in test/integration/test_section_b.
// ============================================================================

#include <string.h>
#include <unity.h>

#include "../../support/FakeEeprom.h"
#include "../../support/MapCompare.h"
#include "mission/RunSave.h"

void setUp(void) {}
void tearDown(void) {}

// A mission standing on Section B's finish, just told. `exploredA`: Section A ran in this run.
static void atFinish(MissionManager &ms, bool exploredA)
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
    if (exploredA) {
        maze::markVisited(ms.explore.map, StoreMapA::kStart);
        ms.explore.map.cell[3] = 0x9A;
        ms.marker.tileKnown = true;
        ms.marker.tile = 5;
    }
}

// The caller's part: after a tick, if a save is due, make it (the robot is standing still).
static bool saveIfDue(RunSave &rs, const MissionManager &ms)
{
    runSaveTick(rs, ms);
    return runSaveDue(rs) && runSaveNow(rs, ms);
}

static void test_nothing_is_saved_unarmed_or_with_no_eeprom()
{
    MissionManager ms;
    atFinish(ms, true);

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

static void test_the_first_finish_saves_both_maps_and_the_finish_only_when_told_to_write()
{
    MissionManager ms;
    atFinish(ms, true);
    FakeEeprom e;
    e.busyCalls = 2;
    RunSave rs;
    runSaveInit(rs, e.port(), storeCheck(e.port()));
    runSaveArm(rs, true);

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
    TEST_ASSERT_TRUE(storeReadMapA(e.port(), a, marker));
    TEST_ASSERT_TRUE(sameMap(ms.explore.map, a));
    TEST_ASSERT_TRUE(marker.known); // the tile the mission told the marker on goes with the map
    TEST_ASSERT_EQUAL(5, marker.tile);
    TEST_ASSERT_TRUE(storeReadMapB(e.port(), b, run));
    TEST_ASSERT_TRUE(sameMap(ms.exploreB.map, b));
    TEST_ASSERT_TRUE(run.finishKnown);
    TEST_ASSERT_EQUAL(150, run.finish);
    TEST_ASSERT_EQUAL(0, run.proved);
    TEST_ASSERT_EQUAL(0, storeCheck(e.port()).mapB);
}

static void test_a_run_that_skipped_section_a_keeps_the_stored_map_a()
{
    FakeEeprom e;
    {
        MissionManager ms;
        atFinish(ms, true);
        RunSave rs;
        runSaveInit(rs, e.port(), storeCheck(e.port()));
        runSaveArm(rs, true);
        TEST_ASSERT_TRUE(saveIfDue(rs, ms));
    }
    StoreMapA before;
    StoredMarker markerBefore;
    TEST_ASSERT_TRUE(storeReadMapA(e.port(), before, markerBefore));

    MissionManager ms;
    atFinish(ms, false);
    RunSave rs;
    runSaveInit(rs, e.port(), storeCheck(e.port()));
    runSaveArm(rs, true);
    TEST_ASSERT_TRUE(saveIfDue(rs, ms));
    StoreMapA after;
    StoredMarker markerAfter;
    TEST_ASSERT_TRUE(storeReadMapA(e.port(), after, markerAfter));
    TEST_ASSERT_TRUE(sameMap(before, after));
    TEST_ASSERT_EQUAL(markerBefore.tile, markerAfter.tile);
    TEST_ASSERT_EQUAL(1, storeCheck(e.port()).mapB); // map B went to the other slot
}

static void test_the_end_of_the_proof_saves_again_in_the_other_slot_and_each_event_once()
{
    MissionManager ms;
    atFinish(ms, false);
    FakeEeprom e;
    RunSave rs;
    runSaveInit(rs, e.port(), storeCheck(e.port()));
    runSaveArm(rs, true);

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
        atFinish(ms, false);
        RunSave rs;
        runSaveInit(rs, e.port(), storeCheck(e.port()));
        runSaveArm(rs, true);
        TEST_ASSERT_TRUE(saveIfDue(rs, ms));
    }
    StoreStatus st = storeCheck(e.port());
    TEST_ASSERT_EQUAL(1, st.mapB);
    TEST_ASSERT_EQUAL(1, st.seqB);

    MissionManager ms;
    atFinish(ms, false);
    RunSave rs;
    runSaveInit(rs, e.port(), st);
    runSaveArm(rs, true);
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
        atFinish(ms, false);
        RunSave rs;
        runSaveInit(rs, e.port(), storeCheck(e.port()));
        runSaveArm(rs, true);
        TEST_ASSERT_TRUE(saveIfDue(rs, ms));
    }
    MissionManager ms;
    atFinish(ms, false);
    RunSave rs;
    runSaveInit(rs, e.port(), storeCheck(e.port()));
    runSaveArm(rs, true);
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
    RUN_TEST(test_the_first_finish_saves_both_maps_and_the_finish_only_when_told_to_write);
    RUN_TEST(test_a_run_that_skipped_section_a_keeps_the_stored_map_a);
    RUN_TEST(test_the_end_of_the_proof_saves_again_in_the_other_slot_and_each_event_once);
    RUN_TEST(test_a_save_goes_to_the_slot_that_does_not_hold_the_newest_copy_from_boot);
    RUN_TEST(test_a_failed_save_is_reported_and_the_good_slot_is_not_given_up);
    return UNITY_END();
}
