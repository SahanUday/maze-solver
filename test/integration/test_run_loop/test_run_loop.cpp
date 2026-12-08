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
// Section B map with its finish, each with a checked way from its start tile to the tile (`wayA`,
// `wayB`) and a proved length.
static void keepMaps(FakeEeprom &e, bool wayA = true, bool wayB = true)
{
    StoreMapA a;
    maze::explorerInit(a);
    maze::markWall(a, StoreMapA::kStart, maze::Dir::West);
    StoredMarker marker;
    marker.known = true;
    marker.tile = StoreMapA::kStart + 1;
    marker.exitKnown = true;
    marker.exit = static_cast<uint8_t>(maze::Dir::North);
    marker.proved = 1;
    StoreMapB b;
    maze::explorerInit(b);
    StoredRun run;
    run.finishKnown = true;
    run.finish = SectionBMap::kStart + 1;
    run.proved = 1;
    if (wayA) {
        maze::markOpen(a, StoreMapA::kStart, maze::Dir::East);
    }
    if (wayB) {
        maze::markOpen(b, SectionBMap::kStart, maze::Dir::East);
    }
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
    FakeEeprom noWayA;
    FakeEeprom noWayB;
    keepMaps(kept);
    keepMaps(noWayA, false, true);
    keepMaps(noWayB, true, false);
    struct Row {
        FakeEeprom *eeprom;
        const LineCalibration *cal;
        PanelMode mode;
        PanelMode shown;
        KeptMode kept;
    };
    const Row rows[] = {
        {&kept, &cal, PanelMode::SpeedSafe, PanelMode::SpeedSafe, KeptMode::Safe},
        {&kept, &cal, PanelMode::SpeedFast, PanelMode::SpeedFast, KeptMode::Fast},
        {&kept, &cal, PanelMode::Explore, PanelMode::Explore, KeptMode::Off},
        {&blank, &cal, PanelMode::SpeedSafe, PanelMode::Refused, KeptMode::Off}, // nothing kept
        {&blank, &cal, PanelMode::Explore, PanelMode::Explore, KeptMode::Off},
        {&kept, nullptr, PanelMode::SpeedFast, PanelMode::Refused, KeptMode::Off}, // no line cal
        {&noWayA, &cal, PanelMode::SpeedSafe, PanelMode::Refused, KeptMode::Off},
        {&noWayB, &cal, PanelMode::SpeedFast, PanelMode::Refused, KeptMode::Off},
    };
    const MissionParams exploring = missionParams();
    for (const Row &r : rows) {
        RunLoop rl;
        runLoopInit(rl, true, r.cal);
        runLoopSetStore(rl, r.eeprom->port(), storeCheck(r.eeprom->port()));
        runLoopSelect(rl, r.mode);
        TEST_ASSERT_EQUAL(static_cast<int>(r.shown),
                          static_cast<int>(runLoopPanelMode(rl, r.mode)));
        TEST_ASSERT_EQUAL(static_cast<int>(r.kept), static_cast<int>(rl.params.kept));
        if (r.kept == KeptMode::Off) {
            TEST_ASSERT_EQUAL_FLOAT(exploring.step.cruiseMmS, rl.params.step.cruiseMmS);
            TEST_ASSERT_EQUAL_FLOAT(exploring.step.wall.kp, rl.params.step.wall.kp);
            continue;
        }
        const bool fast = r.kept == KeptMode::Fast;
        TEST_ASSERT_EQUAL_FLOAT(fast ? KEPT_FAST_SPEED_MM_S : KEPT_SAFE_SPEED_MM_S,
                                rl.params.step.cruiseMmS);
        TEST_ASSERT_EQUAL_FLOAT(KEPT_WALL_KP, rl.params.step.wall.kp);
        TEST_ASSERT_TRUE(rl.params.step.sampleLeadMm <=
                         (fast ? KEPT_FAST_SAMPLE_LEAD_MAX_MM : KEPT_SAMPLE_LEAD_MAX_MM));
        TEST_ASSERT_EQUAL(static_cast<int>(Part::AExit), static_cast<int>(rl.params.parts.first));
        TEST_ASSERT_TRUE(rl.mission.sectionB.finishKnown);
        TEST_ASSERT_TRUE(rl.mission.marker.exitKnown);
        TEST_ASSERT_EQUAL(StoreMapB::kStart + 1, rl.mission.sectionB.finish);
    }

    // Changing the setting while waiting sets the run up again, and back to explore restores it.
    RunLoop rl;
    runLoopInit(rl, true, &cal);
    runLoopSetStore(rl, kept.port(), storeCheck(kept.port()));
    runLoopSelect(rl, PanelMode::SpeedFast);
    TEST_ASSERT_EQUAL(static_cast<int>(KeptMode::Fast), static_cast<int>(rl.params.kept));
    runLoopSelect(rl, PanelMode::SpeedSafe);
    TEST_ASSERT_EQUAL(static_cast<int>(KeptMode::Safe), static_cast<int>(rl.params.kept));
    runLoopSelect(rl, PanelMode::Explore);
    TEST_ASSERT_EQUAL(static_cast<int>(KeptMode::Off), static_cast<int>(rl.params.kept));
    TEST_ASSERT_EQUAL(static_cast<int>(RUN_PART_FIRST), static_cast<int>(rl.params.parts.first));
    TEST_ASSERT_FALSE(rl.mission.sectionB.finishKnown);
}

// The safe run, ended with a wall written to a kept map, saves that map for the fast run and leaves
// the other. The fast run, a run with nothing to correct and a correction that cuts the map's way
// to its goal save nothing. The setting moved after the start changes none of it.
static void test_the_safe_run_saves_the_map_it_corrected()
{
    const LineCalibration cal = World::calibration();
    struct Row {
        PanelMode mode;
        bool editA;
        bool editB;
        bool cut; // the wall found stands across the way
    };
    const Row rows[] = {
        {PanelMode::SpeedSafe, false, false, false}, {PanelMode::SpeedSafe, true, false, false},
        {PanelMode::SpeedSafe, false, true, false},  {PanelMode::SpeedSafe, true, true, false},
        {PanelMode::SpeedSafe, true, true, true},    {PanelMode::SpeedFast, true, true, false},
    };
    for (const Row &r : rows) {
        FakeEeprom e;
        keepMaps(e);
        RunLoop rl;
        runLoopInit(rl, true, &cal);
        runLoopSetStore(rl, e.port(), storeCheck(e.port()));
        runLoopSelect(rl, r.mode);
        rl.mission.stage = RunStage::Running;
        runLoopSelect(rl, PanelMode::Explore);
        rl.mission.stage = RunStage::Done;
        const maze::Dir at = r.cut ? maze::Dir::East : maze::Dir::North;
        if (r.editA) {
            rl.mission.explore.edits = 1;
            maze::markWall(rl.mission.explore.map, StoreMapA::kStart, at);
        }
        if (r.editB) {
            rl.mission.exploreB.edits = 1;
            maze::markWall(rl.mission.exploreB.map, SectionBMap::kStart, at);
        }
        rl.mission.proveA.proved = 1; // as looking for another way leaves them
        rl.mission.sectionB.proved = 1;
        const bool safe = r.mode == PanelMode::SpeedSafe && !r.cut;
        const bool savedA = safe && r.editA;
        const bool savedB = safe && r.editB;
        const uint32_t before = e.writes;
        runSaveTick(rl.save, rl.mission);
        TEST_ASSERT_EQUAL(savedA || savedB, runLoopSaveDue(rl));
        if (runLoopSaveDue(rl)) {
            TEST_ASSERT_TRUE(runLoopSave(rl));
        } else {
            TEST_ASSERT_EQUAL(before, e.writes);
        }

        StoreMapA a;
        StoredMarker marker;
        StoreMapB b;
        StoredRun run;
        TEST_ASSERT_TRUE(storeReadMapA(e.port(), a, marker));
        TEST_ASSERT_TRUE(storeReadMapB(e.port(), b, run));
        TEST_ASSERT_EQUAL(savedA, (a.cell[StoreMapA::kStart] & maze::wallBit(at)) != 0);
        TEST_ASSERT_EQUAL(savedB, (b.cell[SectionBMap::kStart] & maze::wallBit(at)) != 0);
        // A corrected map's route is not the one that was proved.
        TEST_ASSERT_EQUAL(savedA ? 0 : 1, marker.proved);
        TEST_ASSERT_EQUAL(savedB ? 0 : 1, run.proved);
        // Map B goes to its other slot: the copy before it is still there.
        TEST_ASSERT_EQUAL(savedB ? 1 : 0, storeCheck(e.port()).mapB);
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
