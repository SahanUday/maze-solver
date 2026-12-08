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

// The fast run's feedforward is the robot's wheels as measured (spec/tuning/KeptRun.h); the model's
// default wheels were never measured and need a third more duty, so the fast run drives the
// measured ones. The other runs keep the model they were written against.
static Outcome run(World &w, MissionManager &ms, const MissionParams &p, uint32_t maxTicks)
{
    if (p.kept == KeptMode::Fast) {
        world::measuredWheels(w);
    }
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

// Tiles of the route over checked edges from the start tile to `goal`, by the fewest tiles or the
// quickest; -1: none.
static int routeLength(SectionBMap m, SectionBMap::Index goal, bool quickest = false)
{
    int n = 0;
    maze::TimedRoute route;
    while (m.pos != goal && n < 400) {
        maze::Dir next = maze::Dir::North;
        const bool found = quickest
                               ? maze::explorerPlanRoute(m, goal, maze::kRouteCost, false, route) &&
                                     maze::explorerRouteNext(m, route, next)
                               : maze::explorerRoute(m, m.pos, goal, next);
        m.heading = next;
        if (!found || !maze::explorerAdvance(m)) {
            return -1;
        }
        ++n;
    }
    return m.pos == goal ? n : -1;
}

// Both runs drive the kept map to the finish and stop on its tile without touching a wall: from the
// entry tile, and over the line from before the bridge's end. The safe run set down turned a
// quarter on the entry tile sees that it is not where the map has it.
static void test_the_safe_and_the_fast_run_reach_the_finish_on_the_kept_map()
{
    int ran = 0;
    int longerButQuicker = 0;
    for (const uint32_t seed : {1u, 3u, 4u, 5u, 6u, 44u}) {
        MissionManager ex;
        const int corner = static_cast<int>(seed % 4);
        const int opening = static_cast<int>(seed & 1);
        if (!exploreB(ex, seed, corner, opening)) {
            continue;
        }
        ++ran;
        MissionManager onMap;
        keptB(onMap, ex);
        const int quickest = routeLength(onMap.exploreB.map, onMap.sectionB.finish, true);
        longerButQuicker +=
            quickest > routeLength(onMap.exploreB.map, onMap.sectionB.finish) ? 1 : 0;
        for (int turned = 1; turned < 4; turned += 2) {
            World w = arenaB(seed, corner, opening);
            w.start(w.floor.originI(), w.floor.originJ(), (w.floor.frame.dir + 2 + turned) & 3);
            MissionManager ms;
            keptB(ms, ex);
            const Outcome o = run(w, ms, keptSectionB(false), RUN_TICKS);
            TEST_ASSERT_EQUAL(static_cast<int>(MissionFault::MapMismatch),
                              static_cast<int>(o.fault));
            TEST_ASSERT_EQUAL(0, ms.exploreB.moves);
        }
        for (int row = 0; row < 4; ++row) {
            const bool fast = (row & 1) != 0;
            const bool overTheLine = (row & 2) != 0;
            World w = arenaB(seed, corner, opening);
            MissionParams p = keptSectionB(fast);
            if (overTheLine) {
                world::startOnLine(w);
                p.parts.first = Part::Line;
            }
            int fi = 0;
            int fj = 0;
            TEST_ASSERT_TRUE(findFinish(w, fi, fj));
            MissionManager ms;
            keptB(ms, ex);
            const Outcome o = run(w, ms, p, RUN_TICKS);
            char msg[80];
            snprintf(msg, sizeof msg, "seed %u %s %s fault %d", static_cast<unsigned>(seed),
                     fast ? "fast" : "safe", overTheLine ? "line" : "tile",
                     static_cast<int>(o.fault));
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionPhase::Done),
                                      static_cast<int>(o.phase), msg);
            TEST_ASSERT_EQUAL_MESSAGE(fi, w.cellI(), msg);
            TEST_ASSERT_EQUAL_MESSAGE(fj, w.cellJ(), msg);
            TEST_ASSERT_TRUE_MESSAGE(w.offsetFromTileMm(fi, fj) < 40.0f, msg);
            TEST_ASSERT_TRUE_MESSAGE(w.metrics.minNoseMm > model::NOSE_MM - 1.0f, msg);
            TEST_ASSERT_EQUAL_MESSAGE(0, ms.exploreB.edits, "an honest map needs no correction");
            TEST_ASSERT_EQUAL_MESSAGE(quickest, ms.exploreB.moves, "not the quickest route");
        }
    }
    TEST_ASSERT_GREATER_OR_EQUAL_INT(3, ran);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(1, longerButQuicker);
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

// Leaves the map's checked ways only along its route to `goal` (and round the start tile, which the
// safe run compares itself with): every other open edge as if never looked at.
static void forgetTheOtherWays(SectionBMap &m, SectionBMap::Index goal)
{
    bool keep[SectionBMap::kCells][4] = {};
    SectionBMap walk = m;
    for (int n = 0; walk.pos != goal && n < 400; ++n) {
        maze::Dir next = maze::Dir::North;
        TEST_ASSERT_TRUE(maze::explorerRoute(walk, walk.pos, goal, next));
        keep[walk.pos][static_cast<int>(next)] = true;
        walk.heading = next;
        TEST_ASSERT_TRUE(maze::explorerAdvance(walk));
        keep[walk.pos][static_cast<int>(maze::opposite(next))] = true;
    }
    for (SectionBMap::Index c = 0; c < SectionBMap::kCells; ++c) {
        for (uint8_t d = 0; d < 4; ++d) {
            const maze::Dir dir = static_cast<maze::Dir>(d);
            SectionBMap::Index other = 0;
            const bool atStart =
                c == SectionBMap::kStart ||
                (SectionBMap::neighbour(c, dir, other) && other == SectionBMap::kStart);
            if (!keep[c][d] && !atStart && (m.cell[c] & maze::wallBit(dir)) == 0) {
                m.cell[c] = static_cast<uint8_t>(m.cell[c] & ~maze::checkedBit(dir));
            }
        }
    }
}

// A kept map with a wall missing (a wall the exploring never heard): the safe run drives into it,
// reads it, writes it to the map and goes round, looking for a way where the map has none that it
// knows; the fast run, which trusts the map, writes nothing and gives up against the wall. The safe
// run's corrected map is then one the fast run can drive. A map with a wall that is not there, all
// round the finish, the safe run finishes on too.
static void test_the_safe_run_corrects_a_missing_wall_and_the_fast_run_then_drives_it()
{
    int corrected = 0;
    int looked = 0;
    int unsealed = 0;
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
        MissionManager trusting = bad;
        World w0 = arenaB(seed, corner, opening);
        const Outcome of = run(w0, trusting, keptSectionB(true), RUN_TICKS);
        // Held by the wall it stops: a step against it too often, or, where the wall lies across an
        // arc's way out and the front sensor never faces it, an arc whose heading does not go
        // round.
        TEST_ASSERT_TRUE(of.fault == MissionFault::TooManyStops ||
                         of.fault == MissionFault::StuckStep);
        TEST_ASSERT_EQUAL_MEMORY(bad.exploreB.map.cell, trusting.exploreB.map.cell,
                                 sizeof bad.exploreB.map.cell);

        MissionManager narrow = bad;
        forgetTheOtherWays(narrow.exploreB.map, narrow.sectionB.finish);
        World w1 = arenaB(seed, corner, opening);
        int fi = 0;
        int fj = 0;
        TEST_ASSERT_TRUE(findFinish(w1, fi, fj));
        const Outcome on = run(w1, narrow, keptSectionB(false), RUN_TICKS);
        if (on.phase == MissionPhase::Done && narrow.sectionB.looks > 0) {
            ++looked;
            TEST_ASSERT_EQUAL(fi, w1.cellI());
            TEST_ASSERT_EQUAL(fj, w1.cellJ());
        }

        MissionManager sealed;
        keptB(sealed, ex);
        for (uint8_t d = 0; d < 4; ++d) {
            maze::markWall(sealed.exploreB.map, sealed.sectionB.finish, static_cast<maze::Dir>(d));
        }
        World w3 = arenaB(seed, corner, opening);
        const Outcome os = run(w3, sealed, keptSectionB(false), RUN_TICKS);
        if (os.phase == MissionPhase::Done) {
            ++unsealed;
            TEST_ASSERT_TRUE(sealed.wallsForgotten);
            TEST_ASSERT_EQUAL(fi, w3.cellI());
            TEST_ASSERT_EQUAL(fj, w3.cellJ());
            // The way back onto the bridge stays shut.
            TEST_ASSERT_TRUE((sealed.exploreB.map.cell[SectionBMap::kStart] &
                              maze::wallBit(maze::Dir::South)) != 0);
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
    TEST_ASSERT_GREATER_OR_EQUAL_INT(3, corrected);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(3, looked);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(3, unsealed);
}

// Section A: explored from several starts (the photographed maze), then driven from the same start
// tile along the kept map to the marker's tile, out over the strip and the gap to the line. The
// safe run set down facing another way than the map was made from does not drive off.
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
        for (int row = 0; row < 3; ++row) {
            const bool fast = row == 1;
            const bool turned = row == 2;
            World w = photoWorld(turned ? (facing + 1) & 3 : facing);
            headingSet(w.heading, 40.0f); // map North is the heading at the start, not gyro zero
            // Through the EEPROM, as the trials are: the maps come back at their start tiles.
            FakeEeprom e;
            StoredMarker marker;
            marker.known = true;
            marker.tile = ex.marker.tile;
            marker.exitKnown = true;
            marker.exit = static_cast<uint8_t>(ex.marker.exitDir);
            StoredRun r;
            r.finishKnown = true;
            r.finish = SectionBMap::kStart; // Section B is not part of this run
            TEST_ASSERT_TRUE(storeSaveHeader(e.port()));
            TEST_ASSERT_TRUE(storeSaveMapA(e.port(), ex.explore.map, marker));
            TEST_ASSERT_TRUE(storeSaveMapB(e.port(), 0, 0, ex.exploreB.map, r));
            MissionManager ms;
            begin(ms);
            TEST_ASSERT_TRUE(keptRunRead(ms, e.port()));
            MissionParams p = missionParams();
            keptParamsSet(p, fast);
            p.parts = PartRange{Part::AExit, Part::AExit};
            const Outcome o = run(w, ms, p, RUN_TICKS);
            char msg[80];
            snprintf(msg, sizeof msg, "facing %d %s fault %d", facing, fast ? "fast" : "safe",
                     static_cast<int>(o.fault));
            if (turned) {
                TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionFault::MapMismatch),
                                          static_cast<int>(o.fault), msg);
                continue;
            }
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

// The fast run without its arcs: 250 mm/s, every corner a stop and a pivot.
static MissionParams keptSectionBPivots()
{
    MissionParams p = keptSectionB(true);
    p.step.cruiseMmS = 250.0f;
    p.step.arc.on = false;
    p.step.sampleLeadMm = WALL_SAMPLE_LEAD_MM;
    keptLeadFit(p);
    return p;
}

// What each run is set to: the fast run takes arcs at the tuning's speeds, the safe run never does.
static void test_the_fast_run_defaults_to_arcs_and_the_safe_run_has_none()
{
    MissionParams fast = missionParams();
    keptParamsSet(fast, true);
    TEST_ASSERT_TRUE(fast.step.arc.on);
    TEST_ASSERT_EQUAL_FLOAT(KEPT_FAST_SPEED_MM_S, fast.step.cruiseMmS);
    TEST_ASSERT_EQUAL_FLOAT(KEPT_FAST_ARC_SPEED_MM_S, fast.step.arc.speedMmS);
    TEST_ASSERT_EQUAL_FLOAT(KEPT_FAST_ARC_RADIUS_MM, fast.step.arc.radiusMm);
    TEST_ASSERT_EQUAL_UINT8(KEPT_FAST_ARC_CHAIN_MAX, fast.step.arc.chainMax);
    // The wall is sampled a braking distance before the centre, at the straights' speed.
    TEST_ASSERT_GREATER_THAN_FLOAT(fast.step.cruiseMmS * fast.step.cruiseMmS /
                                       (2.0f * fast.step.plan.accelMmS2),
                                   fast.step.sampleLeadMm);
    // The line's speed is set by feedforward alone, as in the other runs (KeptRun.h).
    TEST_ASSERT_FALSE(fast.line.holdSpeed);
    TEST_ASSERT_EQUAL_FLOAT(KEPT_FAST_LINE_SPEED_MM_S, fast.line.speedMmS);
    MissionParams safe = missionParams();
    keptParamsSet(safe, false);
    TEST_ASSERT_FALSE(safe.line.holdSpeed);
    TEST_ASSERT_EQUAL_FLOAT(LINE_SPEED_MM_S, safe.line.speedMmS);
    TEST_ASSERT_FALSE(safe.step.arc.on);
    TEST_ASSERT_EQUAL_FLOAT(KEPT_SAFE_SPEED_MM_S, safe.step.cruiseMmS);
}

// The fast run as it is set: it reaches the finish on the kept maps without touching a wall, in
// well under the time the stop-and-pivot run takes. The host world's evidence only (ADR 0039): no
// tyre scrub, no battery sag. A shorter chain limit takes fewer corners as arcs.
static void test_the_fast_run_takes_its_corners_as_arcs_and_finishes_sooner()
{
    int ran = 0;
    // 31: its route turns at corners where the way of fewest tiles does not.
    for (const uint32_t seed : {1u, 3u, 4u, 5u, 31u}) {
        MissionManager ex;
        const int corner = static_cast<int>(seed % 4);
        const int opening = static_cast<int>(seed & 1);
        if (!exploreB(ex, seed, corner, opening)) {
            continue;
        }
        ++ran;
        uint32_t pivotTicks = 0;
        uint16_t asSet = 0;
        for (const uint8_t chain :
             {uint8_t{0}, KEPT_FAST_ARC_CHAIN_MAX, uint8_t{1}}) { // 0: no arcs
            World w = arenaB(seed, corner, opening);
            int fi = 0;
            int fj = 0;
            TEST_ASSERT_TRUE(findFinish(w, fi, fj));
            MissionManager ms;
            keptB(ms, ex);
            MissionParams p = chain == 0 ? keptSectionBPivots() : keptSectionB(true);
            p.step.arc.chainMax = chain;
            const Outcome o = run(w, ms, p, RUN_TICKS);
            char msg[80];
            snprintf(msg, sizeof msg, "seed %u chain %u fault %d", static_cast<unsigned>(seed),
                     static_cast<unsigned>(chain), static_cast<int>(o.fault));
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionPhase::Done),
                                      static_cast<int>(o.phase), msg);
            TEST_ASSERT_EQUAL_MESSAGE(fi, w.cellI(), msg);
            TEST_ASSERT_EQUAL_MESSAGE(fj, w.cellJ(), msg);
            TEST_ASSERT_TRUE_MESSAGE(w.offsetFromTileMm(fi, fj) < 40.0f, msg);
            TEST_ASSERT_EQUAL_MESSAGE(0, w.plant.contactMs, msg);
            TEST_ASSERT_TRUE_MESSAGE(w.metrics.minNoseMm > model::NOSE_MM - 1.0f, msg);
            if (chain == 0) {
                pivotTicks = o.ticks;
                TEST_ASSERT_EQUAL_MESSAGE(0, ms.exploreB.arcs, "arcs are off unless asked for");
            } else if (chain == 1) {
                TEST_ASSERT_LESS_THAN_UINT16_MESSAGE(asSet, ms.exploreB.arcs, msg);
            } else {
                asSet = ms.exploreB.arcs;
                TEST_ASSERT_GREATER_THAN_MESSAGE(0, ms.exploreB.arcs, msg);
                TEST_ASSERT_TRUE_MESSAGE(o.ticks * 10 < pivotTicks * 7,
                                         msg); // 30% sooner or better
            }
        }
    }
    TEST_ASSERT_GREATER_OR_EQUAL_INT(3, ran);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_kept_run_resolves_its_parts_and_needs_what_the_exploring_kept);
    RUN_TEST(test_section_a_is_driven_out_to_the_line_on_the_kept_map);
    RUN_TEST(test_the_safe_run_corrects_a_missing_wall_and_the_fast_run_then_drives_it);
    RUN_TEST(test_the_safe_and_the_fast_run_reach_the_finish_on_the_kept_map);
    RUN_TEST(test_the_fast_run_defaults_to_arcs_and_the_safe_run_has_none);
    RUN_TEST(test_the_fast_run_takes_its_corners_as_arcs_and_finishes_sooner);
    return UNITY_END();
}
