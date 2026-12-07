// ============================================================================
//  test_run_loop.cpp  --  the tick main.cpp runs: start button, perception, mission.
//  No hardware needed.
// ============================================================================

#include <initializer_list>
#include <unity.h>

#include "../../support/FakeEeprom.h"
#include "mission/RunLoop.h"
#include "panel/PanelStart.h"
#include "../../support/world/Presets.h"
#include "spec/fixed/Hardware.h"
#include "spec/fixed/Rules.h"
#include "spec/tuning/Run.h"

using world::World;

// What main.cpp does each tick: the panel decides `go`, the mission gets it.
static DriveCommand tick(RunLoop &rl, PanelStart &ps, const RobotState &s, uint32_t nowMs,
                         bool button, float *fix = nullptr)
{
    panelStartTick(ps, nowMs, button, PanelMode::Explore);
    float f = 0.0f;
    const DriveCommand c = runLoopTick(rl, s, ps.go, f);
    if (fix != nullptr) {
        *fix = f;
    }
    return c;
}

// A robot with no start button: it stands until the delay after power-up, then runs.
static void test_without_a_button_the_run_begins_after_the_delay()
{
    RunLoop rl;
    runLoopInit(rl, true, nullptr);
    PanelStart ps(false);
    RobotState s;
    const uint32_t bootMs = 1500; // the gyro zeroing took this long
    for (uint32_t t = bootMs; t < bootMs + PANEL_START_DELAY_MS; t += CONTROL_LOOP_PERIOD_MS) {
        const DriveCommand c = tick(rl, ps, s, t, false);
        TEST_ASSERT_FALSE(c.enable);
        TEST_ASSERT_FALSE(rl.mission.start.started);
    }
    tick(rl, ps, s, bootMs + PANEL_START_DELAY_MS, false);
    TEST_ASSERT_TRUE(rl.mission.start.started);
    TEST_ASSERT_TRUE(rl.mission.phase != MissionPhase::WaitStart);
}

// With a button: nothing moves until a press, and the run begins a delay after it is accepted.
static void test_with_a_button_the_run_begins_a_delay_after_the_press()
{
    RunLoop rl;
    runLoopInit(rl, true, nullptr);
    PanelStart ps(true);
    RobotState s;
    uint32_t t = 0;
    for (; t < 1000; t += CONTROL_LOOP_PERIOD_MS) {
        TEST_ASSERT_FALSE(tick(rl, ps, s, t, false).enable);
    }
    TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::WaitStart),
                      static_cast<int>(rl.mission.phase));

    for (uint32_t i = 0; i < PANEL_START_DEBOUNCE_TICKS; ++i, t += CONTROL_LOOP_PERIOD_MS) {
        tick(rl, ps, s, t, true);
    }
    TEST_ASSERT_TRUE(ps.counting);
    const uint32_t acceptedAt = ps.acceptedAtMs;
    for (; t < acceptedAt + PANEL_START_DELAY_MS; t += CONTROL_LOOP_PERIOD_MS) {
        TEST_ASSERT_FALSE(tick(rl, ps, s, t, false).enable); // released, hands off
        TEST_ASSERT_FALSE(rl.mission.start.started);
    }
    tick(rl, ps, s, t, false);
    TEST_ASSERT_TRUE(rl.mission.start.started);
    TEST_ASSERT_TRUE(rl.mission.phase != MissionPhase::WaitStart);
}

static void test_no_gyro_means_no_run()
{
    RunLoop rl;
    runLoopInit(rl, false, nullptr);
    PanelStart ps(false);
    RobotState s;
    DriveCommand c;
    for (uint32_t t = 0; t < PANEL_START_DELAY_MS / 10 + 20; ++t) {
        c = tick(rl, ps, s, t * 10, true);
        TEST_ASSERT_FALSE(c.enable);
    }
    TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Fault), static_cast<int>(rl.mission.phase));
    TEST_ASSERT_EQUAL(static_cast<int>(MissionFault::NoImu), static_cast<int>(rl.mission.fault));
    TEST_ASSERT_FALSE(c.enable);
}

static void test_without_a_line_calibration_the_run_is_walls_only()
{
    RunLoop none;
    runLoopInit(none, true, nullptr);
    TEST_ASSERT_TRUE(none.params.wallsOnly);

    const LineCalibration cal = World::calibration();
    RunLoop with;
    runLoopInit(with, true, &cal);
    TEST_ASSERT_FALSE(with.params.wallsOnly);
}

// The whole thing in the simulated arena: power-up delay, perception from raw sensors, mission,
// motors; from a tile of the maze out over the gap and onto the line.
static void test_a_run_from_power_on_to_the_marker_and_onto_the_line()
{
    for (int facing : {0, 2}) {
        World w;
        world::photoMaze(w);
        w.start(2, 1, facing);
        const LineCalibration cal = World::calibration();
        RunLoop rl;
        runLoopInit(rl, true, &cal);
        PanelStart ps(false); // no button: it starts by itself
        uint32_t lineTicks = 0;
        float worstMm = 0.0f;
        for (uint32_t t = 0; t < RUN_LIMIT_MS / CONTROL_LOOP_PERIOD_MS && lineTicks < 600; ++t) {
            const uint32_t nowMs = t * CONTROL_LOOP_PERIOD_MS;
            // The world's own perception is not used: the loop gets the raw state.
            (void)w.sense();
            float fix = 0.0f;
            panelStartTick(ps, nowMs, false, PanelMode::Explore);
            const DriveCommand c = runLoopTick(rl, w.state, ps.go, fix);
            if (fix != 0.0f) {
                headingSet(w.heading, w.heading.deg - fix);
            }
            w.drive(c);
            if (rl.mission.phase == MissionPhase::Fault) {
                break;
            }
            if (rl.mission.phase == MissionPhase::Line) {
                ++lineTicks;
                const float e = w.lineErrorMm();
                worstMm = e > worstMm ? e : worstMm;
            }
        }
        TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Line), static_cast<int>(rl.mission.phase));
        TEST_ASSERT_TRUE(worstMm < 45.0f);
        TEST_ASSERT_TRUE(w.metrics.minNoseMm > model::NOSE_MM - 1.0f);
    }
}

// What the panel shows of the run: a run that ended with a map save that did not read back ended
// badly, whatever the mission says.
static void test_a_run_whose_map_save_failed_ends_badly()
{
    struct Row {
        RunStage stage;
        bool counting;
        bool saveFailed;
        PanelRun want;
    };
    const Row rows[] = {
        {RunStage::WaitStart, false, false, PanelRun::Waiting},
        {RunStage::WaitStart, true, false, PanelRun::Countdown},
        {RunStage::Running, false, false, PanelRun::Running},
        {RunStage::Done, false, false, PanelRun::EndedOk},
        {RunStage::Done, false, true, PanelRun::EndedBad},
        {RunStage::Fault, false, false, PanelRun::EndedBad},
    };
    for (unsigned i = 0; i < sizeof rows / sizeof rows[0]; ++i) {
        RunLoop rl;
        runLoopInit(rl, true, nullptr);
        rl.mission.stage = rows[i].stage;
        rl.save.failed = rows[i].saveFailed;
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(rows[i].want),
                                  static_cast<int>(runLoopPanelRun(rl, rows[i].counting)), "row");
    }
}

// The loop hands the EEPROM to the save, says when one is due, and writes it when told.
static void test_the_run_loop_saves_through_the_eeprom_it_is_given()
{
    FakeEeprom e;
    RunLoop rl;
    runLoopInit(rl, true, nullptr);
    runLoopSetStore(rl, e.port(), storeCheck(e.port()));
    runSaveArm(rl.save, true);
    TEST_ASSERT_FALSE(runLoopSaveDue(rl));
    rl.mission.stage = RunStage::Running;
    rl.mission.part = Part::BProve;
    rl.mission.sectionB.finishKnown = true;
    runSaveTick(rl.save, rl.mission);
    TEST_ASSERT_TRUE(runLoopSaveDue(rl));
    TEST_ASSERT_EQUAL(0u, e.writes); // nothing is written until the caller has stopped the robot
    TEST_ASSERT_TRUE(runLoopSave(rl));
    TEST_ASSERT_FALSE(runLoopSaveDue(rl));
    TEST_ASSERT_EQUAL(0, storeCheck(e.port()).mapB);
}

// What the exploring left in the EEPROM: a Section A map with its marker and the way out, and a
// Section B map with its finish.
static void keepMaps(FakeEeprom &e)
{
    StoreMapA a;
    maze::explorerInit(a);
    maze::markWall(a, StoreMapA::kStart, maze::Dir::West);
    StoredMarker marker;
    marker.known = true;
    marker.tile = StoreMapA::kStart + 1;
    marker.exitKnown = true;
    marker.exit = static_cast<uint8_t>(maze::Dir::North);
    StoreMapB b;
    maze::explorerInit(b);
    StoredRun run;
    run.finishKnown = true;
    run.finish = SectionBMap::kStart + 1;
    TEST_ASSERT_TRUE(storeSaveHeader(e.port()));
    TEST_ASSERT_TRUE(storeSaveMapA(e.port(), a, marker));
    TEST_ASSERT_TRUE(storeSaveMapB(e.port(), 0, 0, b, run));
}

// A speed run takes the kept maps into the mission and its speeds into the parameters; the panel
// is shown the mode only when it has them (and the line calibration the run needs).
static void test_a_speed_run_is_set_up_from_the_kept_maps_or_refused()
{
    const LineCalibration cal = World::calibration();
    FakeEeprom blank;
    FakeEeprom kept;
    keepMaps(kept);
    struct Row {
        FakeEeprom *eeprom;
        const LineCalibration *cal;
        PanelMode mode;
        PanelMode shown;
        bool fast;
    };
    const Row rows[] = {
        {&kept, &cal, PanelMode::SpeedSafe, PanelMode::SpeedSafe, false},
        {&kept, &cal, PanelMode::SpeedFast, PanelMode::SpeedFast, true},
        {&kept, &cal, PanelMode::Explore, PanelMode::Explore, false},
        {&blank, &cal, PanelMode::SpeedSafe, PanelMode::Refused, false}, // nothing kept
        {&blank, &cal, PanelMode::Explore, PanelMode::Explore, false},
        {&kept, nullptr, PanelMode::SpeedFast, PanelMode::Refused, true}, // no line calibration
    };
    for (const Row &r : rows) {
        RunLoop rl;
        runLoopInit(rl, true, r.cal);
        runLoopSetStore(rl, r.eeprom->port(), storeCheck(r.eeprom->port()));
        runLoopSelect(rl, r.mode);
        TEST_ASSERT_EQUAL(static_cast<int>(r.shown),
                          static_cast<int>(runLoopPanelMode(rl, r.mode)));
        const bool speed = r.shown == PanelMode::SpeedSafe || r.shown == PanelMode::SpeedFast;
        TEST_ASSERT_EQUAL(speed, rl.params.kept.on);
        if (speed) {
            TEST_ASSERT_EQUAL(r.fast, rl.params.kept.freezeMap);
            TEST_ASSERT_EQUAL(!r.fast, rl.params.kept.check);
            TEST_ASSERT_EQUAL(static_cast<int>(Part::AExit),
                              static_cast<int>(rl.params.parts.first));
            TEST_ASSERT_TRUE(rl.mission.sectionB.finishKnown);
            TEST_ASSERT_TRUE(rl.mission.marker.exitKnown);
            TEST_ASSERT_EQUAL(StoreMapB::kStart + 1, rl.mission.sectionB.finish);
        } else {
            TEST_ASSERT_FALSE(rl.mission.sectionB.finishKnown);
        }
    }

    // Changing the setting while waiting sets the run up again, and back to explore restores it.
    RunLoop rl;
    runLoopInit(rl, true, &cal);
    runLoopSetStore(rl, kept.port(), storeCheck(kept.port()));
    runLoopSelect(rl, PanelMode::SpeedFast);
    TEST_ASSERT_TRUE(rl.params.kept.freezeMap);
    runLoopSelect(rl, PanelMode::SpeedSafe);
    TEST_ASSERT_FALSE(rl.params.kept.freezeMap);
    TEST_ASSERT_TRUE(rl.params.kept.check);
    runLoopSelect(rl, PanelMode::Explore);
    TEST_ASSERT_FALSE(rl.params.kept.on);
    TEST_ASSERT_EQUAL(static_cast<int>(RUN_PART_FIRST), static_cast<int>(rl.params.parts.first));
    TEST_ASSERT_FALSE(rl.mission.sectionB.finishKnown);
}

// The safe run, ended on the finish with a wall written to a kept map, saves the corrected maps for
// the fast run; one with nothing to correct, and the fast run, save nothing.
static void test_the_safe_run_saves_the_map_it_corrected()
{
    const LineCalibration cal = World::calibration();
    for (const int edits : {0, 1}) {
        for (const bool safe : {true, false}) {
            FakeEeprom e;
            keepMaps(e);
            RunLoop rl;
            runLoopInit(rl, true, &cal);
            runLoopSetStore(rl, e.port(), storeCheck(e.port()));
            runLoopSelect(rl, safe ? PanelMode::SpeedSafe : PanelMode::SpeedFast);
            runSaveArm(rl.save, false);
            runSaveWriteBack(rl.save, safe);
            rl.mission.stage = RunStage::Done;
            rl.mission.exploreB.edits = static_cast<uint16_t>(edits);
            maze::markWall(rl.mission.exploreB.map, SectionBMap::kStart + 1, maze::Dir::East);
            const uint32_t before = e.writes;
            runSaveTick(rl.save, rl.mission);
            TEST_ASSERT_EQUAL(safe && edits > 0, runLoopSaveDue(rl));
            if (!(safe && edits > 0)) {
                TEST_ASSERT_EQUAL(before, e.writes);
                continue;
            }
            TEST_ASSERT_TRUE(runLoopSave(rl));
            StoreMapB b;
            StoredRun run;
            TEST_ASSERT_TRUE(storeReadMapB(e.port(), b, run));
            TEST_ASSERT_TRUE((b.cell[SectionBMap::kStart + 1] & maze::wallBit(maze::Dir::East)) !=
                             0);
            TEST_ASSERT_TRUE(run.finishKnown);
            TEST_ASSERT_EQUAL(SectionBMap::kStart + 1, run.finish);
            TEST_ASSERT_EQUAL(0, run.proved); // the proved route is no longer the one driven
            StoreMapA a;
            StoredMarker marker;
            TEST_ASSERT_TRUE(storeReadMapA(e.port(), a, marker)); // map A is still there to pair
        }
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_speed_run_is_set_up_from_the_kept_maps_or_refused);
    RUN_TEST(test_the_safe_run_saves_the_map_it_corrected);
    RUN_TEST(test_without_a_button_the_run_begins_after_the_delay);
    RUN_TEST(test_with_a_button_the_run_begins_a_delay_after_the_press);
    RUN_TEST(test_no_gyro_means_no_run);
    RUN_TEST(test_without_a_line_calibration_the_run_is_walls_only);
    RUN_TEST(test_a_run_from_power_on_to_the_marker_and_onto_the_line);
    RUN_TEST(test_a_run_whose_map_save_failed_ends_badly);
    RUN_TEST(test_the_run_loop_saves_through_the_eeprom_it_is_given);
    return UNITY_END();
}
