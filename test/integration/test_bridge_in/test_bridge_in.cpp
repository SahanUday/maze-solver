// ============================================================================
//  test_bridge_in.cpp  --  from the line to Section B (Line, BEntry, then BExplore and BProve) in
//  the host world's Section B preset: the robot is set going on the line's far end, follows its
//  bends, climbs the ramp whose top meets the entry tile, tells the board's end from the black
//  floor and the white frame of marker B, and stops on the entry tile's centre, where Section B's
//  map begins. ADR 0037.
// ============================================================================

#include <initializer_list>
#include <math.h>
#include <stdio.h>
#include <unity.h>

#include "../../support/Seed.h"
#include "../../support/world/Presets.h"
#include "mission/MissionManager.h"
#include "spec/fixed/Hardware.h"
#include "spec/fixed/Rules.h"
#include "spec/tuning/Imu.h"
#include "spec/tuning/Run.h"

using world::Entry;
using world::World;

constexpr int N = SECTION_B_SIZE_TILES;
constexpr uint32_t RUN_TICKS = RUN_LIMIT_MS / CONTROL_LOOP_PERIOD_MS;

void tearDown(void)
{
    seeds::report();
}

static MissionParams paramsFor(Part first, Part last)
{
    MissionParams p = missionParams();
    p.parts.first = first;
    p.parts.last = last;
    return p;
}

struct Outcome {
    MissionPhase phase = MissionPhase::WaitStart;
    MissionFault fault = MissionFault::None;
    bool climbed = false;     // nose-up past the ramp threshold while on the line
    bool entered = false;     // BEntry drove onto the tile
    float entryOffMm = 1e9f;  // the axle from the entry tile's centre when the map began
    float entryYawErrDeg = 0; // the heading then, against square into the maze
    bool markerSeen = false;
};

static float yawErrDeg(const World &w)
{
    const float want = 90.0f * static_cast<float>((w.floor.frame.dir + 2) & 3);
    float d = static_cast<float>(w.plant.yawDeg) - want;
    while (d > 180.0f) {
        d -= 360.0f;
    }
    while (d < -180.0f) {
        d += 360.0f;
    }
    return d;
}

static Outcome run(World &w, MissionManager &ms, const MissionParams &p)
{
    missionReset(ms);
    ms.start.started = true;
    Outcome out;
    for (uint32_t t = 0; t < RUN_TICKS; ++t) {
        const Perception pc = w.sense();
        const Part before = ms.part;
        const bool wasEntering = ms.entering;
        const DriveCommand cmd = missionStep(ms, p, pc);
        if (ms.part == Part::Line) {
            out.climbed = out.climbed || pc.inclineCounts > RAMP_INCLINE_COUNTS ||
                          pc.inclineCounts < -RAMP_INCLINE_COUNTS;
        }
        out.entered = out.entered || ms.entering;
        if (wasEntering && !ms.entering && before == Part::BEntry) {
            out.entryOffMm = w.offsetFromTileMm(w.floor.originI(), w.floor.originJ());
            out.entryYawErrDeg = yawErrDeg(w);
            out.markerSeen = ms.entry.markerSeen;
        }
        const float fix = missionTakeHeadingFix(ms);
        if (fix != 0.0f) {
            headingSet(w.heading, w.heading.deg - fix);
        }
        w.drive(cmd);
        if (ms.phase == MissionPhase::Done || ms.phase == MissionPhase::Fault) {
            break;
        }
    }
    out.phase = ms.phase;
    out.fault = ms.fault;
    return out;
}

// From every corner and opening: along the line, up the ramp, off the board onto the entry tile's
// centre, on marker B, squarely into the maze.
static void test_the_line_ends_on_the_entry_tile_from_every_entry()
{
    const uint32_t master = 11u;
    seeds::note(master);
    for (int corner = 0; corner < 4; ++corner) {
        for (int opening = 0; opening < 2; ++opening) {
            World w;
            world::bridgeIn(w, Entry{N, corner, opening, seeds::derive(master, seeds::MAZE)});
            world::startOnLine(w);
            MissionManager ms;
            const Outcome o = run(w, ms, paramsFor(Part::Line, Part::BEntry));
            char msg[64];
            snprintf(msg, sizeof msg, "corner %d opening %d", corner, opening);
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionFault::None),
                                      static_cast<int>(o.fault), msg);
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionPhase::Done),
                                      static_cast<int>(o.phase), msg);
            TEST_ASSERT_TRUE_MESSAGE(o.climbed, msg);
            TEST_ASSERT_TRUE_MESSAGE(o.entered, msg);
            TEST_ASSERT_TRUE_MESSAGE(o.markerSeen, msg);
            TEST_ASSERT_TRUE_MESSAGE(o.entryOffMm < 20.0f, msg);
            TEST_ASSERT_TRUE_MESSAGE(fabsf(o.entryYawErrDeg) < 5.0f, msg);
            TEST_ASSERT_EQUAL_MESSAGE(w.floor.originI(), w.cellI(), msg);
            TEST_ASSERT_EQUAL_MESSAGE(w.floor.originJ(), w.cellJ(), msg);
        }
    }
}

// Section B's floor reading as high as air (the team's arena, robot 2026-12-04): the line still
// ends on the floor, marker B is still told and the robot stops on the centre, not searching on the
// frame.
static void test_a_floor_that_reads_as_air_still_ends_the_line_on_the_tile()
{
    for (int corner = 0; corner < 4; ++corner) {
        World w;
        Entry e{N, corner, 0, 1u};
        e.darkFloor = true;
        world::bridgeIn(w, e);
        world::startOnLine(w);
        MissionManager ms;
        const Outcome o = run(w, ms, paramsFor(Part::Line, Part::BEntry));
        TEST_ASSERT_EQUAL(static_cast<int>(MissionFault::None), static_cast<int>(o.fault));
        TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Done), static_cast<int>(o.phase));
        TEST_ASSERT_TRUE(o.markerSeen);
        TEST_ASSERT_TRUE(o.entryOffMm < 20.0f);
        TEST_ASSERT_TRUE(fabsf(o.entryYawErrDeg) < 5.0f);
    }
}

// Where the board ends on the entry tile is not assumed: almost at the frame (the end is then told
// late, in the box, and the frame crossed on the line still counts), at the tile's edge, or well
// past it, as on the team's arena (the marker's centre about 195 mm on, robot 2026-12-04), the
// robot stops on the marker.
static void test_wherever_the_board_ends_the_robot_stops_on_the_marker()
{
    for (const float boardEndMm : {100.0f, 110.0f, 125.0f, 195.0f}) {
        for (int corner = 0; corner < 4; ++corner) {
            World w;
            Entry e{N, corner, 1, 1u};
            e.darkFloor = true;
            e.boardEndMm = boardEndMm;
            world::bridgeIn(w, e);
            world::startOnLine(w);
            MissionManager ms;
            const Outcome o = run(w, ms, paramsFor(Part::Line, Part::BEntry));
            char msg[64];
            snprintf(msg, sizeof msg, "board's end %.0f, corner %d", boardEndMm, corner);
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionFault::None),
                                      static_cast<int>(o.fault), msg);
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionPhase::Done),
                                      static_cast<int>(o.phase), msg);
            TEST_ASSERT_TRUE_MESSAGE(o.markerSeen, msg);
            TEST_ASSERT_TRUE_MESSAGE(o.entryOffMm < 20.0f, msg);
            TEST_ASSERT_EQUAL_MESSAGE(w.floor.originI(), w.cellI(), msg);
            TEST_ASSERT_EQUAL_MESSAGE(w.floor.originJ(), w.cellJ(), msg);
        }
    }
}

// No marker on the tile: the run ends in NoMarker, without a map begun from a guessed centre, and
// short of a wall across the tile.
static void test_without_the_marker_the_run_ends_in_no_marker()
{
    for (int corner = 0; corner < 4; ++corner) {
        World w;
        Entry e{N, corner, 0, 1u};
        e.marker = false;
        world::bridgeIn(w, e);
        const int far = (world::CORNER_OUTER_SIDES[corner][0] + 2) & 3;
        w.arena.side(w.floor.originI(), w.floor.originJ(), far) = true;
        w.arena.build();
        world::startOnLine(w);
        MissionManager ms;
        const Outcome o = run(w, ms, paramsFor(Part::Line, Part::BEntry));
        TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Fault), static_cast<int>(o.phase));
        TEST_ASSERT_EQUAL(static_cast<int>(MissionFault::NoMarker), static_cast<int>(o.fault));
        TEST_ASSERT_TRUE(o.entered);
        TEST_ASSERT_FALSE(ms.entry.markerSeen);
        TEST_ASSERT_EQUAL_UINT32(0, w.plant.contactMs);
    }
}

// The whole of Section B from the line: the finish is found and the path proved, as from the tile.
static void test_from_the_line_it_goes_on_to_the_finish_and_proves_the_path()
{
    const uint32_t master = 12u;
    seeds::note(master);
    for (int corner = 0; corner < 4; corner += 2) {
        World w;
        world::bridgeIn(w, Entry{N, corner, 1, seeds::derive(master, seeds::MAZE)});
        world::startOnLine(w);
        MissionManager ms;
        const Outcome o = run(w, ms, paramsFor(Part::Line, Part::BProve));
        TEST_ASSERT_EQUAL(static_cast<int>(MissionFault::None), static_cast<int>(o.fault));
        TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Done), static_cast<int>(o.phase));
        TEST_ASSERT_TRUE(ms.sectionB.finishKnown);
        TEST_ASSERT_TRUE(ms.sectionB.proved > 0);
    }
}

// Placed on the entry tile, BEntry drives nothing: the map begins where it stands.
static void test_placed_on_the_tile_the_entry_does_not_drive()
{
    World w;
    world::bridgeIn(w, Entry{N, 1, 0, 1u});
    world::startOnEntryTile(w);
    MissionManager ms;
    const Outcome o = run(w, ms, paramsFor(Part::BEntry, Part::BEntry));
    TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Done), static_cast<int>(o.phase));
    TEST_ASSERT_FALSE(o.entered);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_the_line_ends_on_the_entry_tile_from_every_entry);
    RUN_TEST(test_a_floor_that_reads_as_air_still_ends_the_line_on_the_tile);
    RUN_TEST(test_wherever_the_board_ends_the_robot_stops_on_the_marker);
    RUN_TEST(test_without_the_marker_the_run_ends_in_no_marker);
    RUN_TEST(test_from_the_line_it_goes_on_to_the_finish_and_proves_the_path);
    RUN_TEST(test_placed_on_the_tile_the_entry_does_not_drive);
    return UNITY_END();
}
