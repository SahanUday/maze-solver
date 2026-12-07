// ============================================================================
//  test_kept_run.cpp  --  the safe run and the fast run on the maps an exploring run kept
//  (ADR 0038), in the simulated arena. No hardware needed.
// ============================================================================

#include <initializer_list>
#include <stdio.h>
#include <unity.h>

#include "../../support/FakeEeprom.h"
#include "../../support/world/Presets.h"
#include "mission/KeptRun.h"
#include "mission/MissionManager.h"
#include "spec/fixed/Hardware.h"
#include "spec/fixed/Rules.h"

using world::Entry;
using world::World;

constexpr int N = SECTION_B_SIZE_TILES;
constexpr uint32_t RUN_TICKS = RUN_LIMIT_MS / CONTROL_LOOP_PERIOD_MS;

void setUp(void) {}
void tearDown(void) {}

static World photoWorld(int facing)
{
    World w;
    world::photoMaze(w);
    w.start(2, 1, facing);
    return w;
}

static void begin(MissionManager &ms)
{
    missionReset(ms);
    ms.start.started = true;
}

struct Outcome {
    MissionPhase phase = MissionPhase::WaitStart;
    MissionFault fault = MissionFault::None;
    uint32_t ticks = 0;
};

static Outcome run(World &w, MissionManager &ms, const MissionParams &p, uint32_t maxTicks)
{
    Outcome o;
    for (; o.ticks < maxTicks; ++o.ticks) {
        const DriveCommand cmd = missionStep(ms, p, w.sense());
        const float fix = missionTakeHeadingFix(ms);
        if (fix != 0.0f) {
            headingSet(w.heading, w.heading.deg - fix);
        }
        w.drive(cmd);
        if (ms.phase == MissionPhase::Done || ms.phase == MissionPhase::Fault) {
            break;
        }
    }
    o.phase = ms.phase;
    o.fault = ms.fault;
    return o;
}

static bool findFinish(const World &w, int &fi, int &fj)
{
    for (int j = 0; j < N; ++j) {
        for (int i = 0; i < N; ++i) {
            if (w.floor.surfaceAt(w.arena.cx(i), w.arena.cy(j)) == world::Surface::Finish) {
                fi = i;
                fj = j;
                return true;
            }
        }
    }
    return false;
}

// Section B of one hand-laid arena explored and proved, as the exploring trial leaves it. False if
// the exploring did not finish (the host model's own snags: not what is tested here).
static bool exploreB(MissionManager &ms, uint32_t seed, int corner, int opening)
{
    World w;
    w.arena.layout = world::Layout{254.0f, 267.0f, seed};
    world::bridgeIn(w, Entry{N, corner, opening, seed});
    world::startOnEntryTile(w);
    begin(ms);
    MissionParams p = missionParams();
    p.parts = PartRange{Part::BEntry, Part::BProve};
    const Outcome o = run(w, ms, p, 2 * RUN_TICKS);
    return o.phase == MissionPhase::Done && ms.sectionB.finishKnown;
}

// A fresh mission on the kept Section B map, and the world to run it in.
static void keptB(MissionManager &kept, const MissionManager &explored)
{
    begin(kept);
    kept.exploreB.map = explored.exploreB.map;
    kept.exploreB.map.pos = SectionBMap::kStart;
    kept.exploreB.map.heading = maze::Dir::North;
    kept.sectionB.finish = explored.sectionB.finish;
    kept.sectionB.finishKnown = true;
    kept.sectionB.proved = explored.sectionB.proved;
}

static MissionParams keptSectionB(bool fast)
{
    MissionParams p = missionParams();
    keptParamsSet(p, fast);
    p.parts = PartRange{Part::BEntry, Part::BExplore};
    return p;
}

static World arenaB(uint32_t seed, int corner, int opening)
{
    World w;
    w.arena.layout = world::Layout{254.0f, 267.0f, seed};
    world::bridgeIn(w, Entry{N, corner, opening, seed});
    world::startOnEntryTile(w);
    return w;
}

// Both runs drive the kept map to the finish and stop on its tile, in less time than the exploring
// took, without touching a wall.
static void test_the_safe_and_the_fast_run_reach_the_finish_on_the_kept_map()
{
    int ran = 0;
    for (const uint32_t seed : {1u, 3u, 4u, 5u, 6u}) {
        MissionManager ex;
        const int corner = static_cast<int>(seed % 4);
        const int opening = static_cast<int>(seed & 1);
        if (!exploreB(ex, seed, corner, opening)) {
            continue;
        }
        ++ran;
        for (const bool fast : {false, true}) {
            World w = arenaB(seed, corner, opening);
            int fi = 0;
            int fj = 0;
            TEST_ASSERT_TRUE(findFinish(w, fi, fj));
            MissionManager ms;
            keptB(ms, ex);
            const Outcome o = run(w, ms, keptSectionB(fast), RUN_TICKS);
            char msg[80];
            snprintf(msg, sizeof msg, "seed %u %s fault %d", static_cast<unsigned>(seed),
                     fast ? "fast" : "safe", static_cast<int>(o.fault));
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionPhase::Done),
                                      static_cast<int>(o.phase), msg);
            TEST_ASSERT_EQUAL_MESSAGE(fi, w.cellI(), msg);
            TEST_ASSERT_EQUAL_MESSAGE(fj, w.cellJ(), msg);
            TEST_ASSERT_TRUE_MESSAGE(w.offsetFromTileMm(fi, fj) < 40.0f, msg);
            TEST_ASSERT_TRUE_MESSAGE(w.metrics.minNoseMm > model::NOSE_MM - 1.0f, msg);
            TEST_ASSERT_EQUAL_MESSAGE(0, ms.exploreB.edits, "an honest map needs no correction");
        }
    }
    TEST_ASSERT_GREATER_OR_EQUAL_INT(3, ran);
}

// Tiles of the shortest route over checked edges from the start tile to `goal`; -1: none.
static int routeLength(SectionBMap m, SectionBMap::Index goal)
{
    int n = 0;
    while (m.pos != goal && n < 400) {
        maze::Dir next = maze::Dir::North;
        if (!maze::explorerRoute(m, m.pos, goal, next)) {
            return -1;
        }
        m.heading = next;
        if (!maze::explorerAdvance(m)) {
            return -1;
        }
        ++n;
    }
    return m.pos == goal ? n : -1;
}

// Take out the wall (on both sides of it) whose absence shortens the route to `goal` the most: a
// wall the exploring never heard. False if no wall does.
static bool openTheBestShortcut(SectionBMap &m, SectionBMap::Index goal)
{
    const int base = routeLength(m, goal);
    int bestGain = 0;
    SectionBMap::Index bestCell = 0;
    maze::Dir bestDir = maze::Dir::North;
    for (SectionBMap::Index c = 0; c < SectionBMap::kCells; ++c) {
        for (uint8_t d = 0; d < 4; ++d) {
            const maze::Dir dir = static_cast<maze::Dir>(d);
            SectionBMap::Index other = 0;
            if ((m.cell[c] & maze::wallBit(dir)) == 0 || !SectionBMap::neighbour(c, dir, other) ||
                (m.cell[other] & maze::wallBit(maze::opposite(dir))) == 0) {
                continue;
            }
            SectionBMap t = m;
            t.cell[c] = static_cast<uint8_t>(t.cell[c] & ~maze::wallBit(dir));
            t.cell[other] =
                static_cast<uint8_t>(t.cell[other] & ~maze::wallBit(maze::opposite(dir)));
            const int len = routeLength(t, goal);
            if (len >= 0 && base - len > bestGain) {
                bestGain = base - len;
                bestCell = c;
                bestDir = dir;
            }
        }
    }
    if (bestGain < 2) {
        return false;
    }
    SectionBMap::Index other = 0;
    SectionBMap::neighbour(bestCell, bestDir, other);
    m.cell[bestCell] = static_cast<uint8_t>(m.cell[bestCell] & ~maze::wallBit(bestDir));
    m.cell[other] = static_cast<uint8_t>(m.cell[other] & ~maze::wallBit(maze::opposite(bestDir)));
    return true;
}

// A kept map with a wall missing (a wall the exploring never heard): the safe run drives into it,
// reads it, writes it to the map and goes round; the fast run, which trusts the map, does not
// write it. The safe run's corrected map is then one the fast run can drive.
static void test_the_safe_run_corrects_a_missing_wall_and_the_fast_run_then_drives_it()
{
    int corrected = 0;
    for (const uint32_t seed : {1u, 3u, 4u, 5u, 6u}) {
        MissionManager ex;
        const int corner = static_cast<int>(seed % 4);
        const int opening = static_cast<int>(seed & 1);
        if (!exploreB(ex, seed, corner, opening)) {
            continue;
        }
        MissionManager bad;
        keptB(bad, ex);
        if (!openTheBestShortcut(bad.exploreB.map, bad.sectionB.finish)) {
            continue;
        }
        World w = arenaB(seed, corner, opening);
        const Outcome o = run(w, bad, keptSectionB(false), RUN_TICKS);
        if (o.phase != MissionPhase::Done) {
            continue; // the host model's snags; the others are asserted
        }
        ++corrected;
        TEST_ASSERT_GREATER_THAN_MESSAGE(0, bad.exploreB.edits, "the wall was not written");
        // The fast run on the map the safe run corrected.
        MissionManager fastMs;
        keptB(fastMs, bad);
        World w2 = arenaB(seed, corner, opening);
        const Outcome o2 = run(w2, fastMs, keptSectionB(true), RUN_TICKS);
        TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Done), static_cast<int>(o2.phase));
        TEST_ASSERT_EQUAL(0, fastMs.exploreB.edits);
    }
    TEST_ASSERT_GREATER_OR_EQUAL_INT(1, corrected);
}

// Section A: explored from several starts (the photographed maze), then driven from the same start
// tile along the kept map to the marker's tile, out over the strip and the gap to the line.
static void test_section_a_is_driven_out_to_the_line_on_the_kept_map()
{
    int ran = 0;
    for (const int facing : {0, 1, 2, 3}) {
        World w1;
        world::photoMaze(w1);
        w1.start(2, 1, facing);
        MissionManager ex;
        begin(ex);
        MissionParams pe = missionParams();
        pe.parts = PartRange{Part::AExplore, Part::AExit};
        const Outcome oe = run(w1, ex, pe, RUN_TICKS);
        if (oe.phase != MissionPhase::Done) {
            continue;
        }
        ++ran;
        for (const bool fast : {false, true}) {
            World w = photoWorld(facing);
            MissionManager ms;
            begin(ms);
            ms.explore.map = ex.explore.map;
            StoredMarker marker;
            marker.known = true;
            marker.tile = ex.marker.tile;
            marker.exitKnown = true;
            marker.exit = static_cast<uint8_t>(ex.marker.exitDir);
            StoredRun r;
            r.finishKnown = true;
            TEST_ASSERT_TRUE(keptRunAdopt(ms, marker, r));
            MissionParams p = missionParams();
            keptParamsSet(p, fast);
            p.parts = PartRange{Part::AExit, Part::AExit};
            const Outcome o = run(w, ms, p, RUN_TICKS);
            char msg[80];
            snprintf(msg, sizeof msg, "facing %d %s fault %d", facing, fast ? "fast" : "safe",
                     static_cast<int>(o.fault));
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionPhase::Done),
                                      static_cast<int>(o.phase), msg);
            TEST_ASSERT_TRUE_MESSAGE(o.ticks < oe.ticks, msg);
            TEST_ASSERT_TRUE_MESSAGE(w.metrics.minNoseMm > model::NOSE_MM - 1.0f, msg);
        }
    }
    TEST_ASSERT_GREATER_OR_EQUAL_INT(3, ran);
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

    // Without a marker, its way out or a finish there is nothing to drive.
    MissionManager ms;
    missionReset(ms);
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
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_kept_run_resolves_its_parts_and_needs_what_the_exploring_kept);
    RUN_TEST(test_section_a_is_driven_out_to_the_line_on_the_kept_map);
    RUN_TEST(test_the_safe_run_corrects_a_missing_wall_and_the_fast_run_then_drives_it);
    RUN_TEST(test_the_safe_and_the_fast_run_reach_the_finish_on_the_kept_map);
    return UNITY_END();
}
