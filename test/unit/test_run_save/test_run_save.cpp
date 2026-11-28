// ============================================================================
//  test_run_save.cpp  --  when the run saves its maps (mission/RunSave.h): at the first finish and
//  after the proof, only when armed, into the slot that does not hold the newest good copy, from a
//  copy taken at the moment of the save. The mission is set up by hand; the whole run is in
//  test/integration/test_section_b.
// ============================================================================

#include <string.h>
#include <unity.h>

#include "../../support/FakeEeprom.h"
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
    }
}

static void untilSettled(RunSave &rs, const MissionManager &ms)
{
    for (int i = 0; i < 100000 && runSaveBusy(rs); ++i) {
        runSaveTick(rs, ms);
    }
}

template <uint8_t N> static bool sameMap(const maze::ExplorerT<N> &a, const maze::ExplorerT<N> &b)
{
    return memcmp(a.cell, b.cell, sizeof a.cell) == 0 &&
           memcmp(a.visited, b.visited, sizeof a.visited) == 0;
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
    TEST_ASSERT_EQUAL(0u, e.writes);
    TEST_ASSERT_FALSE(runSaveBusy(rs));

    RunSave none; // no EEPROM plugged in
    runSaveArm(none, true);
    runSaveTick(none, ms);
    runSaveService(none);
    TEST_ASSERT_FALSE(runSaveBusy(none));
    TEST_ASSERT_EQUAL(0, none.saves);
}

static void test_the_first_finish_saves_both_maps_and_the_finish()
{
    MissionManager ms;
    atFinish(ms, true);
    FakeEeprom e;
    RunSave rs;
    runSaveInit(rs, e.port(), storeCheck(e.port()));
    runSaveArm(rs, true);

    runSaveTick(rs, ms);
    TEST_ASSERT_TRUE(runSaveBusy(rs)); // begun on the tick the finish was told
    TEST_ASSERT_EQUAL(1, rs.saves);
    untilSettled(rs, ms);
    TEST_ASSERT_FALSE(runSaveFailed(rs));
    TEST_ASSERT_EQUAL(1, rs.saves);

    StoreMapA a;
    StoreMapB b;
    StoredRun run;
    TEST_ASSERT_TRUE(storeReadMapA(e.port(), a));
    TEST_ASSERT_TRUE(sameMap(ms.explore.map, a));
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
        runSaveTick(rs, ms);
        untilSettled(rs, ms);
    }
    StoreMapA before;
    TEST_ASSERT_TRUE(storeReadMapA(e.port(), before));

    MissionManager ms;
    atFinish(ms, false);
    RunSave rs;
    runSaveInit(rs, e.port(), storeCheck(e.port()));
    runSaveArm(rs, true);
    runSaveTick(rs, ms);
    untilSettled(rs, ms);
    StoreMapA after;
    TEST_ASSERT_TRUE(storeReadMapA(e.port(), after));
    TEST_ASSERT_TRUE(sameMap(before, after));
    TEST_ASSERT_EQUAL(1, storeCheck(e.port()).mapB); // map B went to the other slot
}

static void test_the_end_of_the_proof_saves_again_after_the_first_save_and_in_the_other_slot()
{
    MissionManager ms;
    atFinish(ms, false);
    FakeEeprom e;
    e.busyCalls = 2;
    RunSave rs;
    runSaveInit(rs, e.port(), storeCheck(e.port()));
    runSaveArm(rs, true);

    runSaveTick(rs, ms);
    TEST_ASSERT_TRUE(storeWriterBusy(rs.writer));
    // The map changes after the save began: the save holds the map as it was.
    const StoreMapB atFirst = ms.exploreB.map;
    ms.exploreB.map.cell[10] = 0x55;
    // The proof ends while the first save is still being written.
    ms.stage = RunStage::Done;
    ms.sectionB.proved = 23;
    runSaveTick(rs, ms);
    TEST_ASSERT_TRUE(rs.pending);
    TEST_ASSERT_EQUAL(1, rs.saves);

    // Let the first one finish and check what it wrote before the second starts.
    while (storeWriterBusy(rs.writer)) {
        runSaveService(rs);
    }
    StoreMapB b;
    StoredRun run;
    TEST_ASSERT_TRUE(storeReadMapB(e.port(), b, run));
    TEST_ASSERT_TRUE(sameMap(atFirst, b));
    TEST_ASSERT_EQUAL(0, run.proved);

    untilSettled(rs, ms);
    TEST_ASSERT_EQUAL(2, rs.saves);
    TEST_ASSERT_FALSE(runSaveFailed(rs));
    const StoreStatus st = storeCheck(e.port());
    TEST_ASSERT_EQUAL(1, st.mapB);
    TEST_ASSERT_EQUAL(1, st.seqB);
    TEST_ASSERT_TRUE(storeReadMapB(e.port(), b, run));
    TEST_ASSERT_TRUE(sameMap(ms.exploreB.map, b));
    TEST_ASSERT_EQUAL(23, run.proved);

    // Each event saves once.
    for (int i = 0; i < 100; ++i) {
        runSaveTick(rs, ms);
    }
    TEST_ASSERT_EQUAL(2, rs.saves);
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
        runSaveTick(rs, ms);
        untilSettled(rs, ms);
    }
    StoreStatus st = storeCheck(e.port());
    TEST_ASSERT_EQUAL(1, st.mapB);
    TEST_ASSERT_EQUAL(1, st.seqB);

    MissionManager ms;
    atFinish(ms, false);
    RunSave rs;
    runSaveInit(rs, e.port(), st);
    runSaveArm(rs, true);
    runSaveTick(rs, ms);
    TEST_ASSERT_EQUAL(0, rs.jobSlot);
    TEST_ASSERT_EQUAL(2, rs.jobSeq);
    untilSettled(rs, ms);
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
        runSaveTick(rs, ms);
        untilSettled(rs, ms);
    }
    MissionManager ms;
    atFinish(ms, false);
    RunSave rs;
    runSaveInit(rs, e.port(), storeCheck(e.port()));
    runSaveArm(rs, true);
    e.writesLeft = 0; // nothing reaches the chip
    runSaveTick(rs, ms);
    untilSettled(rs, ms);
    TEST_ASSERT_TRUE(runSaveFailed(rs));
    TEST_ASSERT_EQUAL(0, rs.goodSlot);
    TEST_ASSERT_EQUAL(0, storeCheck(e.port()).mapB); // the one before is still there

    // The save after the proof goes to the same slot again, and succeeds.
    e.writesLeft = -1;
    ms.stage = RunStage::Done;
    runSaveTick(rs, ms);
    TEST_ASSERT_EQUAL(1, rs.jobSlot);
    untilSettled(rs, ms);
    TEST_ASSERT_FALSE(runSaveFailed(rs));
    TEST_ASSERT_EQUAL(1, storeCheck(e.port()).mapB);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_nothing_is_saved_unarmed_or_with_no_eeprom);
    RUN_TEST(test_the_first_finish_saves_both_maps_and_the_finish);
    RUN_TEST(test_a_run_that_skipped_section_a_keeps_the_stored_map_a);
    RUN_TEST(test_the_end_of_the_proof_saves_again_after_the_first_save_and_in_the_other_slot);
    RUN_TEST(test_a_save_goes_to_the_slot_that_does_not_hold_the_newest_copy_from_boot);
    RUN_TEST(test_a_failed_save_is_reported_and_the_good_slot_is_not_given_up);
    return UNITY_END();
}
