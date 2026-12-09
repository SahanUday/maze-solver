// ============================================================================
//  test_mission.cpp  --  the mission manager's rules: which parts can run, what a kept run needs,
//  the start, a failure, the way out of the marker's tile. Logic only: no simulated robot.
// ============================================================================

#include <initializer_list>
#include <unity.h>

#include "mission/KeptRun.h"
#include "mission/MissionManager.h"
#include "mission/RunSave.h"
#include "spec/fixed/Hardware.h"
#include "spec/fixed/Rules.h"
#include "spec/tuning/CellExplorer.h"
#include "spec/tuning/Imu.h"
#include "spec/tuning/Motion.h"
#include "spec/tuning/Run.h"

// A manager ready to run: reset, and told the run has started.
static void begin(MissionManager &ms)
{
    missionReset(ms);
    ms.start.started = true;
}

// The navigation tests end on the marker's tile; the line is tested on its own below.
static MissionParams stopAtMarker()
{
    MissionParams p = missionParams();
    p.parts.last = Part::AExplore; // the run ends on the marker's tile
    return p;
}

// A kept run starts where the course is already known: not at the exploring parts or the proof,
// and it ends on the finish tile whatever the build's last part is.
static void test_a_kept_run_resolves_its_parts_and_needs_what_the_exploring_kept()
{
    MissionParams p = missionParams();
    keptParamsSet(p, false);
    Part first = Part::AExplore;
    Part last = Part::AExplore;
    TEST_ASSERT_TRUE(mission_detail::resolveRange(p, first, last));
    TEST_ASSERT_EQUAL(static_cast<int>(Part::AExit), static_cast<int>(first));
    TEST_ASSERT_EQUAL(static_cast<int>(Part::BExplore), static_cast<int>(last));
    p.parts.last = Part::BProve;
    TEST_ASSERT_TRUE(mission_detail::resolveRange(p, first, last));
    TEST_ASSERT_EQUAL(static_cast<int>(Part::BExplore), static_cast<int>(last));
    for (const Part bad : {Part::AExplore, Part::AProve, Part::BProve}) {
        p.parts = PartRange{bad, Part::BExplore};
        TEST_ASSERT_FALSE(mission_detail::resolveRange(p, first, last));
    }
    p.parts = PartRange{Part::BEntry, Part::BExplore};
    TEST_ASSERT_TRUE(mission_detail::resolveRange(p, first, last));

    // A pivot jammed on a wall in AExit, where a kept run drives all of Section A, is retried.
    MissionManager ms;
    missionReset(ms);
    ms.part = Part::AExit;
    ms.explore.phase = ExplorePhase::Turn;
    TEST_ASSERT_EQUAL(static_cast<int>(MissionFault::None),
                      static_cast<int>(mission_detail::explorerTurnStall(ms, p, MotionFeedback{})));

    // Without a marker, its way out, a finish or a checked way to them there is nothing to drive.
    missionReset(ms);
    maze::markOpen(ms.explore.map, StoreMapA::kStart, maze::Dir::East);
    maze::markOpen(ms.exploreB.map, SectionBMap::kStart, maze::Dir::East);
    StoredMarker m;
    m.known = m.exitKnown = true;
    m.tile = StoreMapA::kStart + 1;
    m.exit = 1;
    StoredRun r;
    r.finishKnown = true;
    r.finish = SectionBMap::kStart + 1;
    TEST_ASSERT_TRUE(keptRunAdopt(ms, m, r));
    StoredMarker noExit = m;
    noExit.exitKnown = false;
    StoredRun noFinish = r;
    noFinish.finishKnown = false;
    StoredRun offMap = r;
    offMap.finish = SectionBMap::kCells;
    TEST_ASSERT_FALSE(keptRunAdopt(ms, noExit, r));
    TEST_ASSERT_FALSE(keptRunAdopt(ms, m, noFinish));
    TEST_ASSERT_FALSE(keptRunAdopt(ms, m, offMap));
    StoredMarker badExit = m;
    badExit.exit = 4;
    StoredMarker badTile = m;
    badTile.tile = StoreMapA::kCells;
    TEST_ASSERT_FALSE(keptRunAdopt(ms, badExit, r));
    TEST_ASSERT_FALSE(keptRunAdopt(ms, badTile, r));
    StoredMarker cutOff = m;
    cutOff.tile = StoreMapA::kStart - 1;
    StoredRun noWay = r;
    noWay.finish = SectionBMap::kStart - 1;
    TEST_ASSERT_FALSE(keptRunAdopt(ms, cutOff, r));
    TEST_ASSERT_FALSE(keptRunAdopt(ms, m, noWay));
}

static void test_a_failure_set_by_the_caller_cuts_the_motors()
{
    MissionManager ms;
    begin(ms);
    missionFail(ms, MissionFault::NoImu);
    const DriveCommand cmd = missionStep(ms, stopAtMarker(), Perception{});
    TEST_ASSERT_FALSE(cmd.enable);
    TEST_ASSERT_EQUAL(static_cast<int>(MissionFault::NoImu), static_cast<int>(ms.fault));
}

static void test_nothing_moves_until_the_start_button()
{
    MissionManager ms;
    missionReset(ms);
    const MissionParams p = stopAtMarker();
    DriveCommand cmd;
    for (int i = 0; i < 50; ++i) {
        cmd = missionStep(ms, p, Perception{});
    }
    TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::WaitStart), static_cast<int>(ms.phase));
    TEST_ASSERT_FALSE(cmd.enable);
    TEST_ASSERT_EQUAL_INT16(0, cmd.left);
}

// A selection of parts that cannot run is refused before the robot moves.
static void test_a_run_that_cannot_start_is_refused()
{
    struct PartCase {
        Part first;
        Part last;
        bool wallsOnly;
        const char *why;
    };
    const PartCase cases[] = {
        {Part::AExit, Part::Line, false, "the way out needs the map the exploring built"},
        {Part::AProve, Part::Line, false, "the proof needs the map and the marker's tile"},
        {Part::BProve, Part::BProve, false, "Section B's proof carries on a map"},
        {Part::Line, Part::AExplore, false, "the last part is before the first"},
        {Part::Line, Part::Line, true, "no line calibration, nothing to follow"},
    };
    for (const PartCase &c : cases) {
        MissionManager ms;
        begin(ms);
        MissionParams p = missionParams();
        p.parts = PartRange{c.first, c.last};
        p.wallsOnly = c.wallsOnly;
        const DriveCommand cmd = missionStep(ms, p, Perception{});
        TEST_ASSERT_FALSE_MESSAGE(cmd.enable, c.why);
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionPhase::Fault), static_cast<int>(ms.phase),
                                  c.why);
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionFault::BadConfig),
                                  static_cast<int>(ms.fault), c.why);
    }
}

// What each Section B part is, for the manager.
static void test_the_section_b_parts_are_built_and_only_the_proof_carries_on_a_map()
{
    for (const Part part : {Part::BEntry, Part::BExplore, Part::BProve}) {
        TEST_ASSERT_TRUE(partBuilt(part));
    }
    TEST_ASSERT_TRUE(partStartsAlone(Part::BEntry));
    TEST_ASSERT_TRUE(partStartsAlone(Part::BExplore));
    TEST_ASSERT_FALSE(partStartsAlone(Part::BProve));
    TEST_ASSERT_FALSE(partUsesMap(Part::BEntry));
    TEST_ASSERT_TRUE(partUsesMap(Part::BExplore));
    TEST_ASSERT_TRUE(partUsesMap(Part::BProve));
}

static void test_the_sweep_goes_the_way_of_the_turn()
{
    using cell_explorer_detail::sweepTo;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -90.0f, sweepTo(0.0f, -90.0f, 1));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f, sweepTo(0.0f, 90.0f, 3));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 180.0f, sweepTo(0.0f, 180.0f, 2) > 0 ? 180.0f : -1.0f);
    // From 6 degrees off the grid, a right turn to -90 sweeps 96, not 90.
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -96.0f, sweepTo(6.0f, -90.0f, 1));
    // A right turn never comes out positive, a left one never negative.
    TEST_ASSERT_TRUE(sweepTo(-100.0f, -90.0f, 1) < 0.0f);
    TEST_ASSERT_TRUE(sweepTo(100.0f, 90.0f, 3) > 0.0f);
}

static void test_map_directions_run_clockwise_and_the_gyro_counter_clockwise()
{
    MissionManager ms;
    ms.explore.h0 = 10.0f;
    using cell_explorer_detail::gridHeading;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, gridHeading(ms.explore.h0, maze::Dir::North));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -80.0f, gridHeading(ms.explore.h0, maze::Dir::East));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -170.0f, gridHeading(ms.explore.h0, maze::Dir::South));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, gridHeading(ms.explore.h0, maze::Dir::West));
}

static void test_the_default_parameters_are_the_spec()
{
    const MissionParams p = missionParams();
    TEST_ASSERT_EQUAL_FLOAT(ACCEL_MM_S2, p.step.plan.accelMmS2);
    TEST_ASSERT_EQUAL_FLOAT(KP_TURN, p.control.kpTurn);
    TEST_ASSERT_EQUAL_UINT16(MOTOR_PWM_TOP, p.control.pwmTop);
    TEST_ASSERT_EQUAL_UINT16(SECTION_A_SENSE_MS, p.senseMs);
    TEST_ASSERT_EQUAL_UINT8(SECTION_A_RESCANS, p.rescans);
}

// The way out of the marker's tile is read from the three sensors' echoes (markerExitStandStep):
// an edge that heard nothing is open to the outside; a side that heard far is open to the maze.
static void test_the_way_out_is_the_edge_that_heard_nothing()
{
    constexpr uint16_t SILENT = 0xFFFF; // no echo
    enum { F, L, R };
    struct Case {
        uint16_t mm[3]; // front, left, right; SILENT: no echo
        bool candidate[3];
        ExitChoice expect;
        const char *why;
    };
    const Case cases[] = {
        {{SILENT, 100, 100}, {true, true, true}, ExitChoice::Front, "front silent"},
        {{100, SILENT, 100}, {true, true, true}, ExitChoice::Left, "left silent"},
        {{100, 100, SILENT}, {true, true, true}, ExitChoice::Right, "right silent"},
        // Both sides open, the exit the silent one.
        {{100, 700, SILENT}, {true, true, true}, ExitChoice::Right, "exit beside an open side"},
        {{100, SILENT, 700}, {true, true, true}, ExitChoice::Left, "exit beside an open side"},
        // A silent front may be a wall in the dead zone; a silent side cannot.
        {{SILENT, 100, SILENT}, {true, true, true}, ExitChoice::Right, "a side beats the front"},
        {{SILENT, SILENT, 100}, {true, true, true}, ExitChoice::Left, "a side beats the front"},
        // A silent front against an open side that heard far: the silent one is the exit.
        {{SILENT, 700, 100}, {true, true, true}, ExitChoice::Front, "silent over far"},
        // Nothing open, or two as far as each other: no guess.
        {{100, 100, 100}, {true, true, true}, ExitChoice::NoWay, "all walls"},
        {{100, SILENT, SILENT}, {true, true, true}, ExitChoice::NoWay, "two silent sides"},
        {{SILENT, 100, 100}, {false, true, true}, ExitChoice::NoWay, "front already a known wall"},
        {{100, 100, SILENT}, {true, true, false}, ExitChoice::NoWay, "right is an old way"},
        {{100, 700, 700}, {true, true, true}, ExitChoice::NoWay, "two open, none silent"},
    };
    const MissionParams p = missionParams();
    for (const Case &c : cases) {
        for (const bool dropouts : {false, true}) {
            MarkerExit me;
            ExitChoice got = ExitChoice::Wait;
            uint16_t tick = 0;
            for (; tick < 100 && got == ExitChoice::Wait; ++tick) {
                Perception pc;
                // A reading now and then lost (no echo this time).
                const bool lost = dropouts && tick % 5 == 2;
                const uint16_t front = c.mm[F];
                pc.walls.frontValid = front != SILENT && !(lost && front != SILENT);
                pc.walls.frontMm = front;
                pc.walls.leftValid = c.mm[L] != SILENT && !(lost && c.mm[L] != SILENT);
                pc.walls.leftMm = c.mm[L];
                pc.walls.rightValid = c.mm[R] != SILENT && !(lost && c.mm[R] != SILENT);
                pc.walls.rightMm = c.mm[R];
                got = markerExitStandStep(me, pc, p.step.wall, p.senseMs, p.dtMs, c.candidate[F],
                                          c.candidate[L], c.candidate[R]);
                if (tick == 0) {
                    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(ExitChoice::Wait),
                                              static_cast<int>(got), "decided before senseMs");
                }
            }
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(c.expect), static_cast<int>(got), c.why);
            TEST_ASSERT_TRUE_MESSAGE(tick * p.dtMs >= p.senseMs, "decided before senseMs");
        }
    }
}

void setUp(void) {}
void tearDown(void) {}

int main(int, char **)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_kept_run_resolves_its_parts_and_needs_what_the_exploring_kept);
    RUN_TEST(test_a_failure_set_by_the_caller_cuts_the_motors);
    RUN_TEST(test_nothing_moves_until_the_start_button);
    RUN_TEST(test_a_run_that_cannot_start_is_refused);
    RUN_TEST(test_the_section_b_parts_are_built_and_only_the_proof_carries_on_a_map);
    RUN_TEST(test_the_sweep_goes_the_way_of_the_turn);
    RUN_TEST(test_map_directions_run_clockwise_and_the_gyro_counter_clockwise);
    RUN_TEST(test_the_default_parameters_are_the_spec);
    RUN_TEST(test_the_way_out_is_the_edge_that_heard_nothing);
    return UNITY_END();
}
