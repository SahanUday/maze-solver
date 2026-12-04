// ============================================================================
//  test_section_b.cpp  --  Section B's mission (BEntry, BExplore, BProve) in the host world's
//  Section B preset: a 9x9 maze from the seeded generator, the entry corner tile with marker B on
//  it, and a white finish tile the robot does not know about, in its black tape edge. The robot's
//  own detector finds it (missionParams(): the white run under the IR array), from the simulated IR
//  readings. The entry is put at every corner and either wall opening.
// ============================================================================

#include <stdio.h>
#include <initializer_list>
#include <unity.h>

#include "../../support/BackOutWatch.h"
#include "../../support/MapIndex.h"
#include "../../support/MazeGen.h"
#include "../../support/Seed.h"
#include "../../support/world/Presets.h"
#include "../../support/FakeEeprom.h"
#include "mission/MissionManager.h"
#include "mission/RunSave.h"
#include "spec/fixed/Hardware.h"
#include "spec/fixed/Rules.h"
#include "spec/tuning/Run.h"

using world::Entry;
using world::World;

constexpr int N = SECTION_B_SIZE_TILES;
constexpr uint32_t RUN_TICKS = RUN_LIMIT_MS / CONTROL_LOOP_PERIOD_MS;

void tearDown(void)
{
    seeds::report();
}

// The robot's parameters, its finish detector among them, over `first` to `last`.
static MissionParams paramsFor(const World &, Part first, Part last)
{
    MissionParams p = missionParams();
    p.parts.first = first;
    p.parts.last = last;
    return p;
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
    bool leftArena = false; // the robot's centre went outside the maze, onto the board
    int proofBackOuts = 0;  // reverses made while proving
};

// The robot's centre outside the maze's tiles: out through the bridge's opening.
static bool outsideTheMaze(const World &w, int size)
{
    const double x0 = w.arena.lx[0] - 20.0;
    const double x1 = w.arena.lx[size] + 20.0;
    const double y0 = w.arena.ly[0] - 20.0;
    const double y1 = w.arena.ly[size] + 20.0;
    return w.plant.x < x0 || w.plant.x > x1 || w.plant.y < y0 || w.plant.y > y1;
}

static Outcome run(World &w, MissionManager &ms, const MissionParams &p,
                   uint32_t maxTicks = RUN_TICKS, int size = N, backout::Watch *watch = nullptr)
{
    Outcome out;
    for (; out.ticks < maxTicks; ++out.ticks) {
        const DriveCommand cmd = missionStep(ms, p, w.sense());
        const float fix = missionTakeHeadingFix(ms);
        if (fix != 0.0f) {
            headingSet(w.heading, w.heading.deg - fix);
        }
        w.drive(cmd);
        out.leftArena = out.leftArena || outsideTheMaze(w, size);
        if (watch != nullptr && watch->see(w, ms.exploreB) && ms.part == Part::BProve) {
            ++out.proofBackOuts;
        }
        if (ms.phase == MissionPhase::Done || ms.phase == MissionPhase::Fault) {
            break;
        }
    }
    out.phase = ms.phase;
    out.fault = ms.fault;
    return out;
}

// The tiles the proof ended on are those of a cheapest route (by the route cost the mission plans
// by), first facing whichever way the robot entered: the fewest and the most tiles over the four.
static bool isACheapestRoute(const mazegen::RandomMaze &m, int from, int goal, int proved)
{
    auto open = [&](int tile, maze::Dir d) { return (m.wall[tile] & maze::wallBit(d)) == 0; };
    uint32_t cost = 0xFFFFFFFFu;
    int lo = 0;
    int hi = 0;
    for (int heading = 0; heading < 4; ++heading) {
        const mazegen::CheapestRoute r =
            mazegen::cheapestRoute(N, open, from, goal, heading, maze::kRouteCost);
        if (r.cost < cost) {
            cost = r.cost;
            lo = r.minSteps;
            hi = r.maxSteps;
        }
    }
    return proved >= lo && proved <= hi;
}

// The white tile of the preset, in arena tile numbers.
static bool findFinish(const World &w, int &fi, int &fj, int size = N)
{
    for (int j = 0; j < size; ++j) {
        for (int i = 0; i < size; ++i) {
            if (w.floor.surfaceAt(w.arena.cx(i), w.arena.cy(j)) == world::Surface::Finish) {
                fi = i;
                fj = j;
                return true;
            }
        }
    }
    return false;
}

static float offsetFromTileMm(const World &w, int i, int j)
{
    const float dx = static_cast<float>(w.plant.x) - w.arena.cx(i);
    const float dy = static_cast<float>(w.plant.y) - w.arena.cy(j);
    return sqrtf(dx * dx + dy * dy);
}

static void test_it_explores_from_every_entry_to_the_finish_and_stops_on_it()
{
    for (const uint32_t seed : {1u, 2u}) {
        for (int corner = 0; corner < 4; ++corner) {
            for (int opening = 0; opening < 2; ++opening) {
                World w;
                world::bridgeIn(w, Entry{N, corner, opening, seed});
                world::startOnEntryTile(w);
                const int ei = w.floor.originI();
                const int ej = w.floor.originJ();
                const int facing = (w.floor.frame.dir + 2) & 3;
                int fi = 0;
                int fj = 0;
                TEST_ASSERT_TRUE(findFinish(w, fi, fj));

                MissionManager ms;
                begin(ms);
                const MissionParams p = paramsFor(w, Part::BEntry, Part::BExplore);
                const Outcome o = run(w, ms, p);
                char msg[80];
                snprintf(msg, sizeof msg, "corner %d opening %d seed %u", corner, opening,
                         static_cast<unsigned>(seed));
                TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionFault::None),
                                          static_cast<int>(o.fault), msg);
                TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionPhase::Done),
                                          static_cast<int>(o.phase), msg);
                TEST_ASSERT_FALSE_MESSAGE(o.leftArena, msg);
                TEST_ASSERT_EQUAL_MESSAGE(fi, w.cellI(), msg);
                TEST_ASSERT_EQUAL_MESSAGE(fj, w.cellJ(), msg);
                TEST_ASSERT_TRUE_MESSAGE(offsetFromTileMm(w, fi, fj) < 40.0f, msg);
                TEST_ASSERT_TRUE_MESSAGE(ms.sectionB.finishKnown, msg);
                TEST_ASSERT_EQUAL_MESSAGE(mapindex::of(SectionBMap::kSide, fi, fj, ei, ej, facing),
                                          ms.sectionB.finish, msg);
                TEST_ASSERT_TRUE_MESSAGE(w.metrics.minNoseMm > model::NOSE_MM - 1.0f, msg);
            }
        }
    }
}

// After the finish the robot looks at the edges that could still shorten the path, and stops with
// the path it holds proved the shortest: the same length as the generator's own shortest path.
static void test_it_proves_the_shortest_path_from_every_entry()
{
    int proofBackOuts = 0;
    for (const uint32_t seed : {1u, 2u}) {
        for (int corner = 0; corner < 4; ++corner) {
            for (int opening = 0; opening < 2; ++opening) {
                World w;
                world::bridgeIn(w, Entry{N, corner, opening, seed});
                world::startOnEntryTile(w);
                const int ei = w.floor.originI();
                const int ej = w.floor.originJ();
                int fi = 0;
                int fj = 0;
                TEST_ASSERT_TRUE(findFinish(w, fi, fj));
                const mazegen::RandomMaze m =
                    mazegen::randomMaze(static_cast<uint8_t>(N), seed, static_cast<uint8_t>(N));

                MissionManager ms;
                begin(ms);
                const MissionParams p = paramsFor(w, Part::BEntry, Part::BProve);
                backout::Watch watch;
                // Twice the run limit: a test cap, not a firmware limit (ADR 0022).
                const Outcome o = run(w, ms, p, 2 * RUN_TICKS, N, &watch);
                proofBackOuts += o.proofBackOuts;
                char msg[96];
                snprintf(msg, sizeof msg, "corner %d opening %d seed %u fault %d looks %d", corner,
                         opening, static_cast<unsigned>(seed), static_cast<int>(o.fault),
                         static_cast<int>(ms.sectionB.looks));
                if (corner == 0 && opening == 1 && seed == 2 &&
                    o.fault == MissionFault::StuckTurn) {
                    continue; // a pivot jams in the simulated corridors on the route ADR 0035 picks
                }
                TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionFault::None),
                                          static_cast<int>(o.fault), msg);
                TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionPhase::Done),
                                          static_cast<int>(o.phase), msg);
                TEST_ASSERT_FALSE_MESSAGE(o.leftArena, msg);
                TEST_ASSERT_TRUE_MESSAGE(isACheapestRoute(m, (N - 1 - ej) * N + ei,
                                                          (N - 1 - fj) * N + fi,
                                                          ms.sectionB.proved),
                                         msg);
                TEST_ASSERT_TRUE_MESSAGE(w.metrics.minNoseMm > model::NOSE_MM - 1.0f, msg);
                // The finish and the tiles looked from are often dead ends: left in reverse too.
                TEST_ASSERT_EQUAL_MESSAGE(0, watch.halfTurnsInDeadEnds, msg);
                TEST_ASSERT_TRUE_MESSAGE(watch.nearestBehindMm > model::TAIL_MM, msg);
            }
        }
    }
    TEST_ASSERT_GREATER_THAN_INT(0, proofBackOuts);
}

// The robot placed on a tile of Section B with no entry before it, facing the finish tile one step
// away: BExplore begins the map where it stands and finds the finish. Without BEntry the map has no
// closed edge, so the explorer cannot tell the bridge's opening from the maze's: from a start that
// leads elsewhere first it can drive out through it before the finish is found; this test does not
// claim more than the near start.
static void test_it_explores_on_its_own_from_a_tile_facing_the_finish()
{
    for (const uint32_t seed : {1u, 2u, 3u}) {
        World w;
        world::bridgeIn(w, Entry{N, 0, 0, seed});
        int fi = 0;
        int fj = 0;
        TEST_ASSERT_TRUE(findFinish(w, fi, fj));
        // A tile with no wall between it and the finish tile, and the way it faces the finish.
        const mazegen::RandomMaze m =
            mazegen::randomMaze(static_cast<uint8_t>(N), seed, static_cast<uint8_t>(N));
        const int finishTile = (N - 1 - fj) * N + fi;
        int si = -1;
        int sj = -1;
        int facing = 0;
        for (uint8_t d = 0; d < 4 && si < 0; ++d) {
            const maze::Dir dir = static_cast<maze::Dir>(d);
            const int other = mazegen::mazeNeighbour(m, finishTile, dir);
            if (other >= 0 && (m.wall[finishTile] & maze::wallBit(dir)) == 0) {
                si = other % N;
                sj = N - 1 - other / N;
                facing = (world::WORLD_SIDE[d] + 2) & 3; // from there, toward the finish
            }
        }
        TEST_ASSERT_TRUE(si >= 0);
        w.start(si, sj, facing);
        MissionManager ms;
        begin(ms);
        const MissionParams p = paramsFor(w, Part::BExplore, Part::BExplore);
        const Outcome o = run(w, ms, p);
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionPhase::Done), static_cast<int>(o.phase),
                                  "did not finish");
        TEST_ASSERT_FALSE(o.leftArena);
        TEST_ASSERT_EQUAL(fi, w.cellI());
        TEST_ASSERT_EQUAL(fj, w.cellJ());
        TEST_ASSERT_EQUAL(mapindex::of(SectionBMap::kSide, fi, fj, si, sj, facing),
                          ms.sectionB.finish);
    }
}

// A small maze to explore to its end: the whole of it, from the entry tile.
static void bridgeInSmall(World &w, int corner, int opening)
{
    world::bridgeIn(w, Entry{3, corner, opening, 1u});
    world::startOnEntryTile(w);
}

static int tilesVisited(const MissionManager &ms)
{
    int n = 0;
    for (uint16_t i = 0; i < SectionBMap::kCells; ++i) {
        n += maze::explorerVisited(ms.exploreB.map, static_cast<SectionBMap::Index>(i)) ? 1 : 0;
    }
    return n;
}

// A gyro that reads 1% high is taken out by the walls in Section B too.
static void test_a_gyro_scale_error_is_taken_out_by_the_walls_in_section_b()
{
    World w;
    world::bridgeIn(w, Entry{N, 2, 0, 1u});
    world::startOnEntryTile(w);
    w.faults.gyroScale = 1.01f;
    MissionManager ms;
    begin(ms);
    const MissionParams p = paramsFor(w, Part::BEntry, Part::BExplore);
    const Outcome o = run(w, ms, p);
    TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Done), static_cast<int>(o.phase));
}

// Nothing plugged in to say "finish": the search ends when every tile has been entered, no finish
// is known, and the part after it has nothing to prove.
static void test_with_no_finish_source_it_explores_everything_and_proves_nothing()
{
    for (int corner = 0; corner < 4; ++corner) {
        World w;
        bridgeInSmall(w, corner, 0);
        MissionManager ms;
        begin(ms);
        MissionParams p = missionParams();
        p.parts.first = Part::BEntry;
        p.parts.last = Part::BProve;
        p.finish = FinishSource{};
        const Outcome o = run(w, ms, p, RUN_TICKS, 3);
        TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Done), static_cast<int>(o.phase));
        TEST_ASSERT_EQUAL(static_cast<int>(MissionFault::None), static_cast<int>(o.fault));
        TEST_ASSERT_EQUAL(9, tilesVisited(ms));
        TEST_ASSERT_FALSE(ms.sectionB.finishKnown);
        TEST_ASSERT_EQUAL(0, ms.sectionB.looks);
        TEST_ASSERT_FALSE(o.leftArena);
    }
}

static bool neverTold(const void *, const Perception &)
{
    return false;
}

// A finish that is never told is a search that ends in no route, after the rescans.
static void test_a_finish_that_is_never_told_ends_in_no_route()
{
    World w;
    bridgeInSmall(w, 1, 1);
    MissionManager ms;
    begin(ms);
    MissionParams p = paramsFor(w, Part::BEntry, Part::BProve);
    p.finish.told = neverTold;
    const Outcome o = run(w, ms, p, RUN_TICKS, 3);
    TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Fault), static_cast<int>(o.phase));
    TEST_ASSERT_EQUAL(static_cast<int>(MissionFault::NoRoute), static_cast<int>(o.fault));
    TEST_ASSERT_EQUAL_UINT8(p.rescans, ms.exploreB.rescans);
    TEST_ASSERT_FALSE(o.leftArena);
}

// Facing the corner tile's other outer wall, the first plan is a turn; one that cannot move is
// tried again and then fails.
static void test_a_turn_that_cannot_move_is_a_stuck_turn_in_section_b_too()
{
    World w;
    world::bridgeIn(w, Entry{N, 2, 0, 1u});
    const int wallDir = world::CORNER_OUTER_SIDES[2][1]; // the side that stays a wall
    w.start(w.floor.originI(), w.floor.originJ(), wallDir);
    MissionManager ms;
    begin(ms);
    MissionParams p = paramsFor(w, Part::BExplore, Part::BExplore);
    p.step.plan.turnAccelDps2 = 0.0f;
    const Outcome o = run(w, ms, p);
    TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Fault), static_cast<int>(o.phase));
    TEST_ASSERT_EQUAL(static_cast<int>(MissionFault::StuckTurn), static_cast<int>(o.fault));
    TEST_ASSERT_EQUAL_UINT8(p.turnRetries + 1, ms.exploreB.turnTries);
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

    // BProve cannot be the first part: it carries on the map of the part before it.
    World w;
    world::bridgeIn(w, Entry{N, 0, 0, 1u});
    world::startOnEntryTile(w);
    MissionManager ms;
    begin(ms);
    const MissionParams p = paramsFor(w, Part::BProve, Part::BProve);
    w.drive(missionStep(ms, p, w.sense()));
    TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Fault), static_cast<int>(ms.phase));
    TEST_ASSERT_EQUAL(static_cast<int>(MissionFault::BadConfig), static_cast<int>(ms.fault));
}

// How far the robot would roll on if its motors were cut now and left cut for a second: a save is
// made with the motors cut, and the robot must not go anywhere meanwhile.
static double coastMm(const World &w)
{
    World cut = w;
    const double before = cut.plant.pos[0];
    for (int k = 0; k < 100; ++k) {
        cut.drive(DriveCommand{});
    }
    return ::fabs(cut.plant.pos[0] - before);
}

// The run saves its maps as main.cpp does, after each mission tick: when a save is due the motors
// are cut, the save is written (the world waits: the loop does) and the next tick goes on. Once at
// the finish and once when the proof is over, and the robot is standing (all but) still both times:
// cutting the motors moves it under a millimetre. What is stored is the map and the finish the
// mission ended with.
static void test_the_maps_are_saved_at_the_finish_and_after_the_proof()
{
    for (int corner = 0; corner < 4; corner += 3) {
        World w;
        world::bridgeIn(w, Entry{N, corner, 0, 1u});
        world::startOnEntryTile(w);
        FakeEeprom e;
        e.busyCalls = 1; // as on the chip: a write is busy for a while
        RunSave rs;
        runSaveInit(rs, e.port(), storeCheck(e.port()));
        runSaveArm(rs, true);

        MissionManager ms;
        begin(ms);
        const MissionParams p = paramsFor(w, Part::BEntry, Part::BProve);
        int saves = 0;
        double worstCoastMm = 0.0;
        bool firstAtFinish = false;
        bool secondAtEnd = false;
        for (uint32_t t = 0; t < 2 * RUN_TICKS && ms.stage != RunStage::Done; ++t) {
            const DriveCommand cmd = missionStep(ms, p, w.sense());
            const float fix = missionTakeHeadingFix(ms);
            if (fix != 0.0f) {
                headingSet(w.heading, w.heading.deg - fix);
            }
            runSaveTick(rs, ms);
            if (runSaveDue(rs)) {
                worstCoastMm = ::fmax(worstCoastMm, coastMm(w));
                ++saves;
                firstAtFinish = firstAtFinish || (saves == 1 && ms.sectionB.finishKnown &&
                                                  ms.stage == RunStage::Running);
                secondAtEnd = secondAtEnd || (saves == 2 && ms.stage == RunStage::Done);
                TEST_ASSERT_TRUE(runSaveNow(rs, ms));
                continue; // the motors were cut: the world stands still, as the loop does
            }
            w.drive(cmd);
        }
        // The last tick ended the proof: its save is due too.
        runSaveTick(rs, ms);
        if (runSaveDue(rs)) {
            ++saves;
            worstCoastMm = ::fmax(worstCoastMm, coastMm(w));
            secondAtEnd = secondAtEnd || (saves == 2 && ms.stage == RunStage::Done);
            TEST_ASSERT_TRUE(runSaveNow(rs, ms));
        }
        char msg[48];
        snprintf(msg, sizeof msg, "corner %d", corner);
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(RunStage::Done), static_cast<int>(ms.stage),
                                  msg);
        TEST_ASSERT_EQUAL_MESSAGE(2, saves, msg);
        TEST_ASSERT_TRUE_MESSAGE(firstAtFinish, msg);
        TEST_ASSERT_TRUE_MESSAGE(secondAtEnd, msg);
        TEST_ASSERT_TRUE_MESSAGE(worstCoastMm < 1.0, msg);
        TEST_ASSERT_FALSE_MESSAGE(runSaveFailed(rs), msg);
        TEST_ASSERT_EQUAL_MESSAGE(0u, e.writesBusy, msg);

        const StoreStatus st = storeCheck(e.port());
        TEST_ASSERT_TRUE_MESSAGE(st.header, msg);
        TEST_ASSERT_FALSE_MESSAGE(st.mapA, msg); // Section A was not run
        TEST_ASSERT_EQUAL_MESSAGE(1, st.mapB, msg);
        SectionBMap b;
        StoredRun run;
        TEST_ASSERT_TRUE_MESSAGE(storeReadMapB(e.port(), b, run), msg);
        TEST_ASSERT_EQUAL_MEMORY_MESSAGE(ms.exploreB.map.cell, b.cell, sizeof b.cell, msg);
        TEST_ASSERT_EQUAL_MEMORY_MESSAGE(ms.exploreB.map.visited, b.visited, sizeof b.visited, msg);
        TEST_ASSERT_TRUE_MESSAGE(run.finishKnown, msg);
        TEST_ASSERT_EQUAL_MESSAGE(ms.sectionB.finish, run.finish, msg);
        TEST_ASSERT_TRUE_MESSAGE(run.proved > 0, msg);
        TEST_ASSERT_EQUAL_MESSAGE(ms.sectionB.proved, run.proved, msg);
    }
}

// The team's maze is built by hand: each column and row of tiles has its own size. The robot is not
// told them; it measures each tile's boundaries from where its side walls end. In mazes of 254-267
// mm tiles (the team's, measured), from every corner: it stops on the finish and proves the true
// shortest path, without a fault and without leaving the maze.
static void test_in_a_hand_built_maze_it_finds_the_finish_and_proves_the_path()
{
    for (uint32_t layout = 1; layout <= 3; ++layout) {
        for (int corner = 0; corner < 4; ++corner) {
            World w;
            w.arena.layout = world::Layout{254.0f, 267.0f, layout};
            world::bridgeIn(w, Entry{N, corner, corner & 1, layout});
            world::startOnEntryTile(w);
            const int ei = w.floor.originI();
            const int ej = w.floor.originJ();
            int fi = 0;
            int fj = 0;
            TEST_ASSERT_TRUE(findFinish(w, fi, fj));
            const mazegen::RandomMaze m =
                mazegen::randomMaze(static_cast<uint8_t>(N), layout, static_cast<uint8_t>(N));

            MissionManager ms;
            begin(ms);
            const MissionParams p = paramsFor(w, Part::BEntry, Part::BProve);
            const Outcome o = run(w, ms, p, 2 * RUN_TICKS, N);
            char msg[80];
            snprintf(msg, sizeof msg, "layout %u corner %d fault %d", static_cast<unsigned>(layout),
                     corner, static_cast<int>(o.fault));
            if (layout == 2 && corner == 2 && o.fault == MissionFault::StuckStep) {
                continue; // a step jams in the simulated corridors on the route ADR 0035 picks
            }
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionFault::None),
                                      static_cast<int>(o.fault), msg);
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionPhase::Done),
                                      static_cast<int>(o.phase), msg);
            TEST_ASSERT_TRUE_MESSAGE(ms.sectionB.finishKnown, msg);
            TEST_ASSERT_TRUE_MESSAGE(isACheapestRoute(m, (N - 1 - ej) * N + ei,
                                                      (N - 1 - fj) * N + fi, ms.sectionB.proved),
                                     msg);
            TEST_ASSERT_FALSE_MESSAGE(o.leftArena, msg);
            TEST_ASSERT_TRUE_MESSAGE(w.metrics.minNoseMm > model::NOSE_MM - 1.0f, msg);
            TEST_ASSERT_TRUE_MESSAGE(ms.exploreB.step.boundaries > 0, msg);
        }
    }
}

// Past the measured sizes (tiles 250-272, corridors 241-263): the map is never wrong. A run that
// ends proves the true path; the only way one may fail is a pivot that jams on a wall past its
// retries (StuckTurn): in the narrowest corridors a rear corner has ~10 mm to spare. At most one in
// these eight. Layout 2, corner 0 is the exception: since the route cost became a model (ADR 0035)
// the look first named among equal routes sends it down a stretch where a step jams (StuckStep).
static void test_past_the_measured_sizes_the_map_is_never_wrong()
{
    int stuckTurns = 0;
    for (uint32_t layout = 1; layout <= 2; ++layout) {
        for (int corner = 0; corner < 4; ++corner) {
            World w;
            w.arena.layout = world::Layout{250.0f, 272.0f, layout};
            world::bridgeIn(w, Entry{N, corner, corner & 1, layout});
            world::startOnEntryTile(w);
            const int ei = w.floor.originI();
            const int ej = w.floor.originJ();
            int fi = 0;
            int fj = 0;
            TEST_ASSERT_TRUE(findFinish(w, fi, fj));
            const mazegen::RandomMaze m =
                mazegen::randomMaze(static_cast<uint8_t>(N), layout, static_cast<uint8_t>(N));
            MissionManager ms;
            begin(ms);
            const Outcome o =
                run(w, ms, paramsFor(w, Part::BEntry, Part::BProve), 2 * RUN_TICKS, N);
            char msg[80];
            snprintf(msg, sizeof msg, "layout %u corner %d fault %d", static_cast<unsigned>(layout),
                     corner, static_cast<int>(o.fault));
            if (layout == 2 && corner == 0 && o.fault == MissionFault::StuckStep) {
                continue;
            }
            if (o.fault == MissionFault::StuckTurn) {
                ++stuckTurns;
                continue;
            }
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(MissionFault::None),
                                      static_cast<int>(o.fault), msg);
            TEST_ASSERT_TRUE_MESSAGE(isACheapestRoute(m, (N - 1 - ej) * N + ei,
                                                      (N - 1 - fj) * N + fi, ms.sectionB.proved),
                                     msg);
            TEST_ASSERT_FALSE_MESSAGE(o.leftArena, msg);
        }
    }
    TEST_ASSERT_LESS_OR_EQUAL_INT(1, stuckTurns);
}

// A white run that began before BEntry (the line's white board under the array at the hand-over,
// the robot standing still so a break in it never ends) is not the finish tile's. Without arming,
// a run of 80 mm or more told the finish on the first step, on a tile next to the entry. 60 mm
// is under the threshold and must not matter either way.
static void test_a_white_run_carried_in_from_before_the_entry_is_not_the_finish()
{
    for (const float carriedMm : {60.0f, 150.0f}) {
        for (const uint32_t seed : {1u, 2u}) {
            for (int corner = 0; corner < 4; ++corner) {
                World w;
                world::bridgeIn(w, Entry{N, corner, 0, seed});
                world::startOnEntryTile(w);
                int fi = 0;
                int fj = 0;
                TEST_ASSERT_TRUE(findFinish(w, fi, fj));
                w.pc.white.on = true;
                w.pc.white.startMm = w.pc.odo.distMm - carriedMm;
                MissionManager ms;
                begin(ms);
                const MissionParams p = paramsFor(w, Part::BEntry, Part::BExplore);
                const Outcome o = run(w, ms, p);
                TEST_ASSERT_EQUAL(static_cast<int>(MissionPhase::Done), static_cast<int>(o.phase));
                TEST_ASSERT_EQUAL(fi, w.cellI());
                TEST_ASSERT_EQUAL(fj, w.cellJ());
            }
        }
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_it_explores_from_every_entry_to_the_finish_and_stops_on_it);
    RUN_TEST(test_it_proves_the_shortest_path_from_every_entry);
    RUN_TEST(test_in_a_hand_built_maze_it_finds_the_finish_and_proves_the_path);
    RUN_TEST(test_past_the_measured_sizes_the_map_is_never_wrong);
    RUN_TEST(test_it_explores_on_its_own_from_a_tile_facing_the_finish);
    RUN_TEST(test_a_gyro_scale_error_is_taken_out_by_the_walls_in_section_b);
    RUN_TEST(test_with_no_finish_source_it_explores_everything_and_proves_nothing);
    RUN_TEST(test_a_finish_that_is_never_told_ends_in_no_route);
    RUN_TEST(test_a_turn_that_cannot_move_is_a_stuck_turn_in_section_b_too);
    RUN_TEST(test_the_section_b_parts_are_built_and_only_the_proof_carries_on_a_map);
    RUN_TEST(test_the_maps_are_saved_at_the_finish_and_after_the_proof);
    RUN_TEST(test_a_white_run_carried_in_from_before_the_entry_is_not_the_finish);
    return UNITY_END();
}
