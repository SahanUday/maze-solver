// ============================================================================
//  test_mission.cpp  --  the mission manager's rules: parts, kept runs, start, failure, marker
//  exit.
// ============================================================================

#include <initializer_list>
#include <unity.h>

#include "mission/KeptRun.h"
#include "mission/MissionManager.h"
#include "spec/fixed/Hardware.h"
#include "spec/tuning/CellExplorer.h"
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
    TEST_ASSERT_EQUAL(static_cast<int>(KEPT_RUN_PART_FIRST), static_cast<int>(first));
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

// A frozen map records nothing and the route over it is checked, so a fast drive does not stand to
// read the walls before it turns; one that writes the map does.
static void test_a_frozen_drive_goes_on_at_once_and_a_live_one_stands_to_read()
{
    static MissionManager ms;
    const MissionParams p = missionParams();
    for (const bool frozen : {true, false}) {
        missionReset(ms);
        CellExplorer &ce = ms.explore;
        maze::markOpen(ce.map, StoreMapA::kStart, maze::Dir::East);
        cellExplorerStart(ce, MotionFeedback{});
        cellExplorerDriveKept(ce, StoreMapA::kStart + 1, frozen, false);
        MotionTarget target;
        for (int i = 0; i < 3; ++i) {
            cellExplorerStep(ce, p, ExploreInput{}, Perception{}, target);
        }
        TEST_ASSERT_EQUAL_MESSAGE(
            static_cast<int>(frozen ? ExplorePhase::Turn : ExplorePhase::Sense),
            static_cast<int>(ce.phase), frozen ? "frozen" : "live");
    }

    // Straight on, it moves in the tick it decides: a tick with no target would stop the wheels
    // of a robot rolling into Section B.
    for (const bool frozen : {true, false}) {
        missionReset(ms);
        CellExplorer &ce = ms.explore;
        StoreMapA::Index ahead = 0;
        TEST_ASSERT_TRUE(StoreMapA::neighbour(StoreMapA::kStart, maze::Dir::North, ahead));
        maze::markOpen(ce.map, StoreMapA::kStart, maze::Dir::North);
        cellExplorerStart(ce, MotionFeedback{});
        cellExplorerDriveKept(ce, ahead, frozen, false);
        MotionTarget target;
        cellExplorerStep(ce, p, ExploreInput{}, Perception{}, target);
        TEST_ASSERT_EQUAL_MESSAGE(frozen, target.speedRefMmS > 0.0f, frozen ? "frozen" : "live");
    }
}

// Wheels at rest where a move's profile ends have arrived at once, a little short of it or past it,
// on the target or on the way: not 2 s later as a stuck step, nor by
// backing to a point it ran past. Far short is not arrived.
static void test_a_move_at_rest_by_its_end_has_arrived()
{
    struct Row {
        float shortMm;
        bool onTarget, arrives;
        const char *name;
    };
    const Row rows[] = {
        {12.0f, false, true, "short, on the way"}, {-40.0f, false, true, "past, on the way"},
        {-40.0f, true, true, "past, on target"},   {12.0f, true, true, "short, on target"},
        {80.0f, true, false, "far short"},
    };
    static MissionManager ms;
    const MissionParams p = missionParams();
    for (const Row &r : rows) {
        missionReset(ms);
        CellExplorer &ce = ms.explore;
        cellExplorerStart(ce, MotionFeedback{});
        if (r.onTarget) {
            cellExplorerDriveKept(ce, ce.map.pos, true, false);
        }
        ce.phase = ExplorePhase::Step;
        ce.decided = true;
        ce.step.openAhead = true;
        ce.step.straight.targetMm = 300.0f; // the profile has reached the end
        ce.step.straight.refMm = 300.0f;
        Perception pc;
        pc.motion.distMm = 300.0f - r.shortMm;
        MotionTarget target;
        ExploreStatus st = ExploreStatus::Running;
        for (int i = 0; i < 30 && st == ExploreStatus::Running && ce.phase == ExplorePhase::Step;
             ++i) {
            st = cellExplorerStep(ce, p, ExploreInput{}, pc, target);
        }
        TEST_ASSERT_EQUAL_MESSAGE(
            r.arrives, st == ExploreStatus::AtTarget || ce.phase != ExplorePhase::Step, r.name);
    }
}

// The corner before the target is taken from rest, for the side walls to centre the robot, unless
// the drive says the target needs no centring; a corner farther from it is an arc either way.
static void test_the_corner_before_the_target_is_an_arc_only_when_asked()
{
    static MissionManager ms;
    const StoreMapA::Index north = StoreMapA::kStart - StoreMapA::kSide;
    const StoreMapA::Index east1 = north + 1;
    const struct {
        bool arcIntoTarget;
        StoreMapA::Index target;
        int expect; // -1 a right turn, 0 none
        const char *what;
    } rows[] = {
        {false, east1, 0, "corner before the target, not asked"},
        {true, east1, -1, "corner before the target, asked"},
        {false, east1 + 1, -1, "corner two before the target"},
    };
    for (const auto &r : rows) {
        missionReset(ms);
        CellExplorer &ce = ms.explore;
        maze::markOpen(ce.map, StoreMapA::kStart, maze::Dir::North);
        maze::markOpen(ce.map, north, maze::Dir::East);
        maze::markOpen(ce.map, east1, maze::Dir::East);
        ce.targetMode = ce.quickest = ce.mapFrozen = true;
        ce.arcIntoTarget = r.arcIntoTarget;
        ce.target = r.target;
        TEST_ASSERT_TRUE_MESSAGE(
            maze::explorerPlanRoute(ce.map, ce.target, maze::kRouteCost, false, ce.route), r.what);
        TEST_ASSERT_EQUAL_MESSAGE(r.expect, cell_explorer_detail::cornerAfter(ce, ce.map.heading),
                                  r.what);
    }
}

// An arc is eased as the settings say; the one it runs straight into takes the chain's speed.
static void test_an_arc_is_taken_as_set_and_the_next_one_is_chained()
{
    static MissionManager ms;
    MissionParams p = missionParams();
    p.step.cruiseMmS = 650.0f;
    p.step.arc = ArcParams{true, 475.0f, 0.0f, 8};
    p.step.arc.rampFrac = 0.3f;
    p.step.arc.chainSpeedMmS = 450.0f;
    missionReset(ms);
    CellExplorer &ce = ms.explore;
    // North, right, then at once left.
    const StoreMapA::Index first = StoreMapA::kStart - StoreMapA::kSide;
    const StoreMapA::Index second = first + 1;
    maze::markOpen(ce.map, StoreMapA::kStart, maze::Dir::North);
    maze::markOpen(ce.map, first, maze::Dir::East);
    maze::markOpen(ce.map, second, maze::Dir::North);
    maze::markOpen(ce.map, second - StoreMapA::kSide, maze::Dir::North);
    ce.targetMode = ce.quickest = ce.mapFrozen = true;
    ce.target = second - 2 * StoreMapA::kSide;
    TEST_ASSERT_TRUE(maze::explorerPlanRoute(ce.map, ce.target, maze::kRouteCost, false, ce.route));
    ce.arcTurn = -1;
    cell_explorer_detail::beginArc(ce, p, 100.0f, 100.0f, 475.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.3f, ce.arc.rampFrac);
    TEST_ASSERT_TRUE(cell_explorer_detail::finishArc(ce, p, MotionFeedback{}));
    TEST_ASSERT_EQUAL(static_cast<int>(ExplorePhase::Arc), static_cast<int>(ce.phase));
    TEST_ASSERT_EQUAL_FLOAT(450.0f, ce.arc.speedMmS);
}

// An arc entered to one side leaves the robot short or long on the next leg, and the next arc is
// begun that much later or sooner.
static void test_the_next_arc_allows_for_an_arc_entered_off_centre()
{
    const struct {
        int8_t turn;   // of the arc just driven
        float sideMm;  // at its entry, + right
        float shiftMm; // of the next entry
        float exitSideMm;
        const char *what;
    } rows[] = {
        {-1, 12.0f, -12.0f, -8.0f, "right turn entered right: sooner"},
        {-1, -12.0f, 12.0f, -8.0f, "right turn entered left: later"},
        {1, 12.0f, 12.0f, 8.0f, "left turn entered right: later"},
    };
    for (const auto &r : rows) {
        static MissionManager ms;
        MissionParams p = missionParams();
        p.step.arc = ArcParams{true, 450.0f, 0.0f, 8};
        p.step.arc.entryLateMm = 25.0f;
        p.step.arc.exitWideMm = 8.0f;
        missionReset(ms);
        CellExplorer &ce = ms.explore;
        // North, a turn, then at once the other way.
        const StoreMapA::Index first = StoreMapA::kStart - StoreMapA::kSide;
        const maze::Dir side = r.turn < 0 ? maze::Dir::East : maze::Dir::West;
        const StoreMapA::Index second = static_cast<StoreMapA::Index>(first - r.turn);
        maze::markOpen(ce.map, StoreMapA::kStart, maze::Dir::North);
        maze::markOpen(ce.map, first, side);
        maze::markOpen(ce.map, second, maze::Dir::North);
        maze::markOpen(ce.map, second - StoreMapA::kSide, maze::Dir::North);
        ce.targetMode = ce.quickest = ce.mapFrozen = true;
        ce.target = second - 2 * StoreMapA::kSide;
        TEST_ASSERT_TRUE(
            maze::explorerPlanRoute(ce.map, ce.target, maze::kRouteCost, false, ce.route));
        ce.arcTurn = r.turn;
        ce.arcSideMm = r.sideMm;
        cell_explorer_detail::beginArc(ce, p, 100.0f, 100.0f, 450.0f);
        TEST_ASSERT_TRUE(cell_explorer_detail::finishArc(ce, p, MotionFeedback{}));
        // Half a tile of radius: between the two arcs lies the late start.
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.01f, ce.arc.targetMm + 25.0f + r.shiftMm,
                                         ce.step.straight.targetMm, r.what);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(r.exitSideMm, ce.step.exitSideMm, r.what);
    }
}

// The map's wall beyond a corner tile places the arc's entry: on the leg toward it, instead of an
// arc begun at once, and while an arc has hardly begun.
static void test_an_arc_entry_is_placed_by_the_wall_ahead()
{
    static MissionManager ms;
    MissionParams p = missionParams();
    p.step.arc = ArcParams{true, 450.0f, 0.0f, 8};
    p.step.arc.entryLateMm = 25.0f;
    p.step.arc.fixGateMm = 70.0f;
    p.step.arc.fixAgreeMm = 15.0f;
    p.step.arc.fixSquareDeg = 12.0f;
    p.step.arc.fixTiles = 2;
    p.step.arc.fixIntoMm = 35.0f;
    missionReset(ms);
    CellExplorer &ce = ms.explore;
    // North, right, at once left, and a wall straight on past that corner.
    const StoreMapA::Index first = StoreMapA::kStart - StoreMapA::kSide;
    const StoreMapA::Index second = first + 1;
    maze::markOpen(ce.map, StoreMapA::kStart, maze::Dir::North);
    maze::markOpen(ce.map, first, maze::Dir::East);
    maze::markOpen(ce.map, second, maze::Dir::North);
    maze::markOpen(ce.map, second - StoreMapA::kSide, maze::Dir::North);
    ce.targetMode = ce.quickest = ce.mapFrozen = true;
    ce.target = second - 2 * StoreMapA::kSide;
    TEST_ASSERT_TRUE(maze::explorerPlanRoute(ce.map, ce.target, maze::kRouteCost, false, ce.route));
    ce.map.pos = first;
    ce.map.heading = maze::Dir::East;
    float front = 0.0f;
    maze::markWall(ce.map, second + 1, maze::Dir::East);
    TEST_ASSERT_FALSE(cell_explorer_detail::arcEntryFront(ce, p, front)); // past an edge not seen
    maze::markWall(ce.map, second, maze::Dir::East);
    TEST_ASSERT_TRUE(cell_explorer_detail::arcEntryFront(ce, p, front));
    const float entry = p.step.frontStopMm + 0.5f * static_cast<float>(TILE_PITCH_MM) - 25.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, entry, front);

    // Two readings on the way in that put the entry at `atMm`.
    const auto hear = [&](float atMm) {
        MotionFeedback fb;
        fb.headingDeg = cell_explorer_detail::gridHeading(ce.h0, maze::Dir::East);
        WallView wv;
        wv.frontValid = true;
        for (const float shortMm : {60.0f, 30.0f}) {
            fb.distMm = atMm - shortMm;
            wv.frontMm = static_cast<uint16_t>(front + shortMm + 0.5f);
            frontTrailPush(ce.trail, fb, wv);
        }
    };
    ce.map.pos = StoreMapA::kStart;
    ce.map.heading = maze::Dir::North;
    ce.arcTurn = -1;
    ce.arcSideMm = 30.0f; // by the odometer alone the next arc would begin at once
    cell_explorer_detail::beginArc(ce, p, 100.0f, 100.0f, 450.0f);
    const float end = ce.arc.targetMm;
    ce.map.pos = first;
    ce.map.heading = maze::Dir::East;
    hear(end + 40.0f); // ... the wall says farther on
    ce.map.pos = StoreMapA::kStart;
    ce.map.heading = maze::Dir::North;
    MotionFeedback fb;
    fb.distMm = end;
    TEST_ASSERT_TRUE(cell_explorer_detail::finishArc(ce, p, fb));
    TEST_ASSERT_EQUAL(static_cast<int>(ExplorePhase::Step), static_cast<int>(ce.phase));
    fb.headingDeg = cell_explorer_detail::gridHeading(ce.h0, maze::Dir::East);
    cell_explorer_detail::placeArcEntry(ce, p, fb);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, end + 40.0f, ce.step.straight.targetMm);

    cell_explorer_detail::beginArc(ce, p, end, end, 450.0f);
    hear(end + 20.0f);
    for (const float inMm : {36.0f, 10.0f}) { // too far in, then early enough
        fb.distMm = end + inMm;
        cell_explorer_detail::placeRunningArc(ce, p, fb);
        TEST_ASSERT_FLOAT_WITHIN(1.0f, inMm > 35.0f ? end : end + 20.0f, ce.arc.startMm);
    }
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

static void test_the_sweep_goes_the_way_of_the_turn()
{
    using cell_explorer_detail::sweepTo;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -90.0f, sweepTo(0.0f, -90.0f, 1));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f, sweepTo(0.0f, 90.0f, 3));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 180.0f, sweepTo(0.0f, 180.0f, 2));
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

// Entering the target facing the way out, a drive asked to roll out passes the centre at that speed
// instead of stopping, and is at the target once over it; facing any other way it stops.
static void test_a_drive_facing_the_way_out_rolls_over_the_target()
{
    static MissionManager ms;
    const MissionParams p = missionParams();
    for (const bool facing : {true, false}) {
        missionReset(ms);
        CellExplorer &ce = ms.explore;
        cellExplorerStart(ce, MotionFeedback{});
        maze::markOpen(ce.map, StoreMapA::kStart, maze::Dir::East);
        maze::explorerFace(ce.map, maze::Dir::East);
        cellExplorerDriveKept(ce, StoreMapA::kStart + 1, true, false);
        cellExplorerRollOut(ce, facing ? maze::Dir::East : maze::Dir::North, 300.0f);
        // Planned as the drive plans it standing, before its first move.
        TEST_ASSERT_TRUE(
            maze::explorerPlanRoute(ce.map, ce.target, maze::kRouteCost, false, ce.route));
        ce.phase = ExplorePhase::Step;
        MotionFeedback fb;
        straightBegin(ce.step.straight, fb, 250.0f, 600.0f, 0.0f, 0.0f);
        TEST_ASSERT_TRUE(cell_explorer_detail::onWallsReady(ce, p));
        TEST_ASSERT_EQUAL(facing, ce.rollingOut);
        TEST_ASSERT_EQUAL_FLOAT(facing ? 300.0f : 0.0f, ce.step.straight.vEndMmS);
        if (facing) {
            // Over the centre, still rolling: at the target.
            Perception pc;
            pc.motion.distMm = 260.0f;
            pc.motion.speedMmS = 300.0f;
            ce.step.straight.refMm = 255.0f;
            ce.step.straight.refSpeedMmS = 300.0f;
            ce.step.openAhead = true;
            MotionTarget target;
            TEST_ASSERT_EQUAL(
                static_cast<int>(ExploreStatus::AtTarget),
                static_cast<int>(cellExplorerStep(ce, p, ExploreInput{}, pc, target)));
        }
    }
}

// The fast run's way back to Section A's marker tile takes the last corner as an arc when the
// setting asks; the safe run stops and turns there.
static void test_the_fast_run_arcs_into_the_marker_tile_and_the_safe_run_does_not()
{
    static MissionManager ms;
    for (const bool fast : {false, true}) {
        MissionParams p = missionParams();
        keptParamsSet(p, fast);
        missionReset(ms);
        cellExplorerStart(ms.explore, MotionFeedback{});
        ms.marker.tile = StoreMapA::kStart + 1;
        mission_detail::beginExit(ms, p, MotionFeedback{});
        TEST_ASSERT_EQUAL_MESSAGE(fast && KEPT_FAST_ARC_INTO_MARKER, ms.explore.arcIntoTarget,
                                  fast ? "fast" : "safe");
        // ... and, arriving facing the way out, rolls on over the tile.
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(fast && KEPT_FAST_ROLL_OFF_MARKER ? p.approachSpeedMmS
                                                                          : 0.0f,
                                        ms.explore.rollOutMmS, fast ? "fast" : "safe");
    }
}

// Each kept run steers with its own gains (KeptRun.h); the line keeps the explore's gains, and
// only the fast run has its own line acceleration and entry speed.
static void test_each_kept_run_has_its_own_gains_and_the_line_keeps_the_explores()
{
    for (const bool fast : {false, true}) {
        MissionParams p = missionParams();
        keptParamsSet(p, fast);
        // Its own braking rate, and the late start of its arcs.
        TEST_ASSERT_EQUAL_FLOAT(fast ? KEPT_FAST_DECEL_MM_S2 : 0.0f, p.step.plan.decelMmS2);
        TEST_ASSERT_EQUAL_FLOAT(KEPT_FAST_ARC_ENTRY_LATE_MM, p.step.arc.entryLateMm);
        TEST_ASSERT_EQUAL_FLOAT(fast ? KEPT_FAST_KP_TURN : KEPT_SAFE_KP_TURN, p.control.kpTurn);
        TEST_ASSERT_EQUAL_FLOAT(fast ? KEPT_FAST_KD_TURN : KEPT_SAFE_KD_TURN, p.control.kdTurn);
        TEST_ASSERT_EQUAL_FLOAT(fast ? KEPT_FAST_KI_TURN_HOLD : KEPT_SAFE_KI_TURN_HOLD,
                                p.control.kiHold);
        TEST_ASSERT_EQUAL_FLOAT(fast ? KEPT_FAST_KP_DISTANCE : KEPT_SAFE_KP_DISTANCE,
                                p.control.kpDist);
        TEST_ASSERT_EQUAL_FLOAT(fast ? KEPT_FAST_KI_DISTANCE : KEPT_SAFE_KI_DISTANCE,
                                p.control.kiDist);
        TEST_ASSERT_EQUAL_FLOAT(KP_TURN, p.lineControl.kpTurn);
        TEST_ASSERT_EQUAL_FLOAT(KD_TURN, p.lineControl.kdTurn);
        TEST_ASSERT_EQUAL_FLOAT(KP_DISTANCE, p.lineControl.kpDist);
        // ... and the fast run drives it on the wheels as measured.
        TEST_ASSERT_EQUAL_FLOAT(fast && KEPT_FAST_LINE_MEASURED_FF ? KEPT_FAST_FF_PWM_PER_MM_S
                                                                   : FEEDFORWARD_PWM_PER_MM_S,
                                p.lineControl.ffPwmPerMmS);
        // The line's acceleration: the fast run's own, the safe run the explore's.
        TEST_ASSERT_EQUAL_FLOAT(fast ? KEPT_FAST_LINE_ACCEL_MM_S2 : LINE_ACCEL_MM_S2,
                                p.line.accelMmS2);
        TEST_ASSERT_EQUAL_FLOAT(fast ? KEPT_FAST_LINE_SEARCH_RATE_DPS : LINE_SEARCH_RATE_DPS,
                                p.line.searchRateDps);
        TEST_ASSERT_EQUAL_FLOAT(fast ? KEPT_FAST_LINE_TO_B_SPEED_MM_S : LINE_TO_B_SPEED_MM_S,
                                p.entry.speedMmS);
    }
}

// A run with no line to use records the one it drives; the fast run, given the explore's, slows
// before the bend in it where the run without one speeds on.
static void test_the_line_is_recorded_or_its_bends_slowed_for()
{
    // The explore's line: straight for 600 mm, then a 90 degree bend.
    LineProfile bend;
    bend.count = 30;
    for (uint8_t i = 0; i < bend.count; ++i) {
        bend.heading[i] = static_cast<int8_t>(i < 10 ? 0 : (i < 13 ? (i - 9) * 15 : 45));
    }
    Perception pc;
    pc.line.valid = true;
    pc.line.onLine = true;
    for (const bool kept : {false, true}) {
        MissionManager ms;
        MissionParams p = missionParams();
        keptParamsSet(p, true);
        p.lineUse.planDeg = 0.0f;      // the bend as a bend, not a planned corner (below)
        p.lineUse.steerLeadMm = 60.0f; // ... turned into as a corner, whatever it is tuned to
        p.lineUse.tightDeg = 25.0f;
        p.lineUse.turnDps = 170.0f; // ... and slowed for: under 400 mm/s in this bend
        if (kept) {
            ms.lineRec.profile = bend;
        }
        pc.motion = MotionFeedback{};
        pc.motion.distMm = 2000.0f;
        mission_detail::partBegin(ms, Part::Line, p, pc.motion);
        ms.line.refSpeedMmS = 400.0f;
        pc.motion.distMm = 2560.0f; // 40 mm before the bend
        pc.motion.speedMmS = 400.0f;
        MotionTarget t;
        mission_detail::runLine(ms, p, pc, t);
        TEST_ASSERT_TRUE_MESSAGE(kept ? t.speedRefMmS < 400.0f : t.speedRefMmS >= 400.0f,
                                 kept ? "kept" : "none");
        // ... and turns into it before the array sees it, where the run without one goes on.
        TEST_ASSERT_TRUE_MESSAGE(kept ? t.headingRefDeg > 1.0f : t.headingRefDeg < 1.0f,
                                 kept ? "kept steer" : "none steer");
        // ... at the corner's rate, the inner wheel free to slow.
        TEST_ASSERT_TRUE_MESSAGE(kept ? t.yawRateRefDps > 1.0f && !t.forwardOnly
                                      : t.yawRateRefDps == 0.0f,
                                 kept ? "kept corner" : "none corner");
        if (kept) {
            // In the corner the line reads far off, but the speed is the corner's, not cut further.
            pc.line.errMm = 30.0f;
            for (int i = 0; i < 60; ++i) {
                mission_detail::runLine(ms, p, pc, t);
            }
            TEST_ASSERT_TRUE(t.speedRefMmS > 250.0f);
            pc.line.errMm = 0.0f;
        }
        // Only the run without one records.
        TEST_ASSERT_EQUAL_MESSAGE(kept ? 30 : 10, ms.lineRec.profile.count, kept ? "kept" : "none");
        // Near the line's start plain white is not searched for.
        const Perception seen = pc;
        pc.motion.distMm = 2100.0f;
        pc.line.onLine = false;
        pc.line.allWhite = true;
        pc.floor = FloorClass::White;
        mission_detail::runLine(ms, p, pc, t);
        TEST_ASSERT_TRUE(ms.line.mode == LineFollow::Mode::Follow);
        pc = seen;
    }
}

// The record is used only if an earlier run made it, and only as far as it reaches: else the line
// is driven at its own speed. A run with none would take its first two samples for a record, and a
// line longer than the record would be driven blind at the straights' speed.
static void test_the_line_past_its_record_is_driven_at_the_lines_own_speed()
{
    MissionParams p = missionParams();
    keptParamsSet(p, true);
    p.lineUse.straightMmS = p.line.speedMmS + 200.0f;
    struct Row {
        uint8_t saved; // samples of a straight line saved by an earlier run
        float along;
        bool fast;
        const char *name;
    };
    const Row rows[] = {
        {0, 600.0f, false, "no record"},
        {10, 300.0f, true, "inside the record"},
        {10, 900.0f, false, "past its end"},
    };
    for (const Row &r : rows) {
        MissionManager ms;
        ms.lineRec.profile.count = r.saved;
        Perception pc;
        pc.line.valid = true;
        pc.line.onLine = true;
        mission_detail::partBegin(ms, Part::Line, p, pc.motion);
        MotionTarget t;
        float fastest = 0.0f;
        for (int i = 0; i < 200; ++i) { // up to speed at `along`, and past the first samples
            ms.line.refSpeedMmS = p.line.speedMmS;
            pc.motion.distMm = i < 100 ? 2.0f * static_cast<float>(i) : r.along;
            mission_detail::runLine(ms, p, pc, t);
            fastest = t.speedRefMmS > fastest && i >= 100 ? t.speedRefMmS : fastest;
        }
        TEST_ASSERT_EQUAL_MESSAGE(r.fast, fastest > p.line.speedMmS + 1.0f, r.name);
    }
}

// The fast run rolls over marker B into Section B only when its kept route goes straight on from
// the entry tile; rolling, the entry is driven at its own speed and ends as the axle passes the
// marker's middle, without braking.
// With the marker missed it rolls on just the same, from where the side walls put the middle.
static void test_the_fast_run_rolls_into_section_b_when_its_way_goes_straight_on()
{
    MissionParams p = missionParams();
    keptParamsSet(p, true);
    p.entry.speedMmS = 100.0f;
    p.entry.rollSpeedMmS = 200.0f;
    for (const maze::Dir first : {maze::Dir::North, maze::Dir::East}) {
        MissionManager ms;
        missionReset(ms);
        SectionBMap::Index finish = 0;
        TEST_ASSERT_TRUE(SectionBMap::neighbour(SectionBMap::kStart, first, finish));
        maze::markOpen(ms.exploreB.map, SectionBMap::kStart, first);
        TEST_ASSERT_EQUAL(first == maze::Dir::North,
                          mission_detail::keptFirstStepAhead(ms.exploreB, p, finish));
        // The entry off the line is told as much.
        ms.part = Part::Line;
        ms.line.mode = LineFollow::Mode::OnFloor;
        ms.sectionB.finish = finish;
        mission_detail::partBegin(ms, Part::BEntry, p, MotionFeedback{});
        TEST_ASSERT_EQUAL(first == maze::Dir::North && KEPT_FAST_ROLL_INTO_B, ms.entry.rollThrough);
        TEST_ASSERT_EQUAL_FLOAT(ms.entry.rollThrough ? 200.0f : 100.0f, ms.entry.drive.vMaxMmS);
    }

    for (const bool roll : {false, true}) {
        BridgeEntry be;
        be.rollThrough = roll;
        be.markerSeen = true;
        be.markerCentreMm = 1000.0f;
        Perception pc;
        pc.motion.distMm = 900.0f;
        pc.motion.speedMmS = 330.0f;
        bridgeEntryBegin(be, p.entry, pc.motion, 800.0f, 0.0f);
        MotionTarget t;
        pc.motion.distMm = 995.0f;
        TEST_ASSERT_EQUAL(static_cast<int>(EntryStatus::Running),
                          static_cast<int>(bridgeEntryStep(be, p.entry, p.pattern, p.step.wall,
                                                           p.step.plan, pc, p.dtMs, t)));
        // Stopping, the drive now ends on the middle; rolling, it runs on to the give-up line.
        TEST_ASSERT_TRUE_MESSAGE(roll ? be.drive.targetMm > 1100.0f : be.drive.targetMm < 1010.0f,
                                 roll ? "roll" : "stop");
        pc.motion.distMm = 1001.0f;
        const EntryStatus st =
            bridgeEntryStep(be, p.entry, p.pattern, p.step.wall, p.step.plan, pc, p.dtMs, t);
        TEST_ASSERT_EQUAL(static_cast<int>(roll ? EntryStatus::RolledIn : EntryStatus::Running),
                          static_cast<int>(st));
    }

    // Marker missed: both walls from 800 mm put the middle at 980.
    BridgeEntryParams e = p.entry;
    e.wallsToCentreMm = 180.0f;
    e.wallsArmMm = 0.0f;
    BridgeEntry be;
    be.rollThrough = true;
    Perception pc;
    pc.walls.left = true;
    pc.walls.right = true;
    pc.motion.speedMmS = 330.0f;
    pc.motion.distMm = 800.0f;
    bridgeEntryBegin(be, e, pc.motion, 800.0f, 0.0f);
    MotionTarget target;
    for (const float at : {800.0f, 870.0f, 975.0f, 981.0f}) {
        pc.motion.distMm = at;
        const EntryStatus st =
            bridgeEntryStep(be, e, p.pattern, p.step.wall, p.step.plan, pc, p.dtMs, target);
        TEST_ASSERT_EQUAL(
            static_cast<int>(at < 980.0f ? EntryStatus::Running : EntryStatus::RolledIn),
            static_cast<int>(st));
        TEST_ASSERT_TRUE_MESSAGE(be.drive.targetMm > 1100.0f, "the walls must not brake it");
    }
}

// A sharp corner of the record is one arc, begun when the array tells it within the corner's
// window, and taken once; the line follower has the line again after it.
static void test_a_sharp_corner_of_the_line_is_one_arc_begun_by_the_array()
{
    // Straight for 600 mm, then 84 degrees right within 120 mm: halfway round at 642 mm.
    LineProfile line;
    line.count = 30;
    for (uint8_t i = 0; i < line.count; ++i) {
        line.heading[i] = static_cast<int8_t>(i <= 10 ? 0 : (i == 11 ? -30 : -42));
    }
    MissionParams p = missionParams();
    keptParamsSet(p, true);
    p.lineUse.planDeg = 60.0f; // the corner's window and turn-in, whatever they are tuned to
    p.lineUse.planMaxDeg = 0.0f;
    p.lineUse.planBeforeMm = 200.0f;
    p.lineUse.planAfterMm = 80.0f;
    p.lineUse.steerLeadMm = 60.0f;
    p.lineUse.steerMaxDeg = 30.0f;
    p.lineUse.tightDeg = 25.0f;
    p.lineUse.planTriggerErrMm = 18.0f;
    struct Row {
        float along, errMm;
        bool arc;
    };
    const Row rows[] = {
        {300.0f, -25.0f, false}, // before the window
        {500.0f, 25.0f, false},  // in it, the line off the other way
        {500.0f, -25.0f, true},  // in it, the line off to the corner's side
    };
    for (const Row &r : rows) {
        MissionManager ms;
        ms.lineRec.profile = line;
        Perception pc;
        pc.line.valid = true;
        pc.line.onLine = true;
        pc.motion.distMm = 1000.0f;
        mission_detail::partBegin(ms, Part::Line, p, pc.motion);
        ms.line.refSpeedMmS = 300.0f;
        pc.motion.distMm = 1000.0f + r.along;
        pc.motion.speedMmS = 300.0f;
        pc.line.errMm = r.errMm;
        MotionTarget t;
        mission_detail::runLine(ms, p, pc, t);
        TEST_ASSERT_EQUAL(r.arc, ms.lineArcOn);
        if (!r.arc) {
            continue;
        }
        TEST_ASSERT_TRUE(t.rolling);
        // Halfway round: turning right, still in the arc.
        pc.motion.distMm = 0.5f * (ms.lineArc.startMm + ms.lineArc.targetMm);
        pc.motion.headingDeg = -42.0f;
        mission_detail::runLine(ms, p, pc, t);
        TEST_ASSERT_TRUE(ms.lineArcOn);
        TEST_ASSERT_TRUE(t.yawRateRefDps < 0.0f);
        // Round: the follower has it, and the same corner, the line gone, is not taken again.
        pc.motion.distMm = ms.lineArc.targetMm + 1.0f;
        pc.motion.headingDeg = -84.0f;
        pc.line.errMm = 0.0f;
        mission_detail::runLine(ms, p, pc, t);
        TEST_ASSERT_FALSE(ms.lineArcOn);
        // A search from here goes the corner's way.
        TEST_ASSERT_EQUAL_FLOAT(-1.0f, ms.line.side);
        // Still short of where the record has the corner, but it is turned: not turned again.
        TEST_ASSERT_FLOAT_WITHIN(1.0f, -84.0f, t.headingRefDeg);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, t.yawRateRefDps);
        pc.line.onLine = false;
        pc.line.allWhite = true;
        mission_detail::runLine(ms, p, pc, t);
        TEST_ASSERT_FALSE(ms.lineArcOn);
    }
}

int main(int, char **)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_sharp_corner_of_the_line_is_one_arc_begun_by_the_array);
    RUN_TEST(test_the_fast_run_rolls_into_section_b_when_its_way_goes_straight_on);
    RUN_TEST(test_the_line_is_recorded_or_its_bends_slowed_for);
    RUN_TEST(test_the_line_past_its_record_is_driven_at_the_lines_own_speed);
    RUN_TEST(test_each_kept_run_has_its_own_gains_and_the_line_keeps_the_explores);
    RUN_TEST(test_the_fast_run_arcs_into_the_marker_tile_and_the_safe_run_does_not);
    RUN_TEST(test_a_drive_facing_the_way_out_rolls_over_the_target);
    RUN_TEST(test_a_kept_run_resolves_its_parts_and_needs_what_the_exploring_kept);
    RUN_TEST(test_a_frozen_drive_goes_on_at_once_and_a_live_one_stands_to_read);
    RUN_TEST(test_a_move_at_rest_by_its_end_has_arrived);
    RUN_TEST(test_the_corner_before_the_target_is_an_arc_only_when_asked);
    RUN_TEST(test_an_arc_is_taken_as_set_and_the_next_one_is_chained);
    RUN_TEST(test_the_next_arc_allows_for_an_arc_entered_off_centre);
    RUN_TEST(test_an_arc_entry_is_placed_by_the_wall_ahead);
    RUN_TEST(test_a_failure_set_by_the_caller_cuts_the_motors);
    RUN_TEST(test_nothing_moves_until_the_start_button);
    RUN_TEST(test_a_run_that_cannot_start_is_refused);
    RUN_TEST(test_the_sweep_goes_the_way_of_the_turn);
    RUN_TEST(test_map_directions_run_clockwise_and_the_gyro_counter_clockwise);
    RUN_TEST(test_the_way_out_is_the_edge_that_heard_nothing);
    return UNITY_END();
}
