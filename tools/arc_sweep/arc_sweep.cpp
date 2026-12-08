// ============================================================================
//  tools/arc_sweep/arc_sweep.cpp  --  how quickly the fast run finishes Section B in the host
//  world, for settings of its straights and of its corners taken as arcs. A PC program: it is not
//  part of the firmware or of `pio test`.
//
//  Build and run (any copy of Unity does; `pio test -e native` fetches one):
//
//    U=.pio/libdeps/native/Unity/src; F=tools/arc_sweep/arc_sweep.cpp
//    g++ -std=gnu++17 -O2 -Iinclude -Ilib/maze -I$U $F $U/unity.c -o /tmp/arc_sweep
//
//    /tmp/arc_sweep                      the built-in grid of settings, 12 mazes
//    /tmp/arc_sweep 20 grid              the grid on 20 mazes
//    /tmp/arc_sweep 12 one 1 350 600 175 100 8
//                                        one setting: arcs cruise accel arcSpeed radius chain
//    /tmp/arc_sweep 30 course            the whole course, on 30 pairs of mazes
//
//  ARC_FIRST=n starts the mazes at seed n (default 1; not for `course`).
//
//  Each maze is explored once, at the explore's settings, the way the first trial leaves it; then
//  every setting drives that map as the fast run does, from the entry tile to the finish tile. A
//  run counts only if it finishes on the tile without touching a wall. Times are the host world's,
//  and the world has no tyre scrub, no battery and no measured yaw feedforward: they say which
//  settings are worth trying on the robot, not what the robot will do.
// ============================================================================

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../test/support/world/Presets.h"
#include "mission/KeptRun.h"
#include "mission/MissionManager.h"
#include "spec/fixed/Hardware.h"
#include "spec/fixed/Rules.h"

using world::Entry;
using world::World;

constexpr int N = SECTION_B_SIZE_TILES;
constexpr uint32_t RUN_TICKS = RUN_LIMIT_MS / CONTROL_LOOP_PERIOD_MS;
constexpr int MAX_MAZES = 64;
constexpr int MAX_SETTINGS = 256;

struct Setting {
    bool arcs = false;
    float cruise = 250.0f;
    float accel = 600.0f;
    float arcSpeed = 250.0f;
    float radius = 0.0f;
    int chain = 1;
    bool lineHold = KEPT_FAST_LINE_HOLD_SPEED; // the distance loop holds the line speed
};

struct Maze {
    uint32_t seed = 0;
    int corner = 0;
    int opening = 0;
};

struct Outcome {
    bool finished = false;
    bool touched = false;
    int fault = 0;
    uint32_t ticks = 0;
    int arcs = 0;
    int turns = 0;
};

// The test world's helpers are written for Unity, whose runner wants these two.
extern "C" void setUp(void) {}
extern "C" void tearDown(void) {}

static uint32_t *g_partTicks = nullptr; // ticks spent in each Part, when set
static MissionManager g_explored[MAX_MAZES];
static MissionManager g_kept;
static Maze g_mazes[MAX_MAZES];
static Setting g_settings[MAX_SETTINGS];

static void begin(MissionManager &ms)
{
    missionReset(ms);
    ms.start.started = true;
}

static void arena(World &w, const Maze &m)
{
    w.arena.layout = world::Layout{254.0f, 267.0f, m.seed};
    world::bridgeIn(w, Entry{N, m.corner, m.opening, m.seed});
    world::startOnEntryTile(w);
}

static Outcome run(World &w, MissionManager &ms, const MissionParams &p, uint32_t maxTicks)
{
    Outcome o;
    for (; o.ticks < maxTicks; ++o.ticks) {
        if (g_partTicks != nullptr) {
            ++g_partTicks[static_cast<int>(ms.part)];
        }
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
    o.fault = static_cast<int>(ms.fault);
    o.finished = ms.phase == MissionPhase::Done;
    return o;
}

// Section B explored and proved, as the exploring trial leaves it.
static bool exploreB(MissionManager &ms, const Maze &m)
{
    World w;
    arena(w, m);
    begin(ms);
    MissionParams p = missionParams();
    p.parts = PartRange{Part::BEntry, Part::BProve};
    const Outcome o = run(w, ms, p, 2 * RUN_TICKS);
    return o.finished && ms.sectionB.finishKnown;
}

static MissionParams fastParams(const Setting &s)
{
    MissionParams p = missionParams();
    keptParamsSet(p, true);
    p.parts = PartRange{Part::BEntry, Part::BExplore};
    p.step.cruiseMmS = s.cruise;
    p.step.plan.accelMmS2 = s.accel;
    p.step.sampleLeadMm = WALL_SAMPLE_LEAD_MM;
    keptLeadFit(p);
    p.line.holdSpeed = s.lineHold;
    p.step.arc.on = s.arcs;
    p.step.arc.speedMmS = s.arcSpeed;
    p.step.arc.radiusMm = s.radius;
    p.step.arc.chainMax = static_cast<uint8_t>(s.chain);
    return p;
}

static Outcome fastRun(const MissionManager &explored, const Maze &m, const Setting &s)
{
    World w;
    arena(w, m);
    int fi = 0;
    int fj = 0;
    findFinish(w, fi, fj);
    MissionManager &ms = g_kept;
    begin(ms);
    ms.exploreB.map = explored.exploreB.map;
    ms.exploreB.map.pos = SectionBMap::kStart;
    ms.exploreB.map.heading = maze::Dir::North;
    ms.sectionB.finish = explored.sectionB.finish;
    ms.sectionB.finishKnown = true;
    ms.sectionB.proved = explored.sectionB.proved;
    Outcome o = run(w, ms, fastParams(s), RUN_TICKS);
    const bool onFinish = w.cellI() == fi && w.cellJ() == fj && w.offsetFromTileMm(fi, fj) < 40.0f;
    o.touched = w.plant.contactMs > 0 || w.metrics.minNoseMm < model::NOSE_MM - 1.0f;
    o.finished = o.finished && onFinish;
    o.arcs = ms.exploreB.arcs;
    o.turns = ms.exploreB.turns;
    return o;
}

static int addGrid()
{
    int n = 0;
    Setting base;
    g_settings[n++] = base; // the fast run as it is: stops and pivots
    const float cruise[] = {250.0f, 300.0f, 350.0f, 400.0f};
    const float accel[] = {600.0f, 800.0f, 1000.0f};
    const float arcSpeed[] = {200.0f, 250.0f, 300.0f};
    for (const float c : cruise) {
        for (const float a : accel) {
            Setting s;
            s.cruise = c;
            s.accel = a;
            if (c != 250.0f || a != 600.0f) {
                g_settings[n++] = s; // straights only, no arcs
            }
            for (const float v : arcSpeed) {
                if (v > c) {
                    continue;
                }
                for (const int chain : {1, 3, 8}) {
                    for (const float radius : {0.0f, 100.0f}) {
                        Setting t = s;
                        t.arcs = true;
                        t.arcSpeed = v;
                        t.chain = chain;
                        t.radius = radius;
                        if (n < MAX_SETTINGS) {
                            g_settings[n++] = t;
                        }
                    }
                }
            }
        }
    }
    return n;
}

static void report(const Setting &s, int mazes, const Outcome *res)
{
    int ok = 0;
    long total = 0;
    uint32_t worst = 0;
    int touched = 0;
    int arcs = 0;
    int turns = 0;
    for (int i = 0; i < mazes; ++i) {
        if (res[i].finished && !res[i].touched) {
            ++ok;
            total += res[i].ticks;
            worst = res[i].ticks > worst ? res[i].ticks : worst;
            arcs += res[i].arcs;
            turns += res[i].turns;
        } else if (res[i].touched) {
            ++touched;
        }
    }
    // The outer wheel's speed in the arc: what the motor has to reach for the turn.
    const float radius = s.radius > 0.0f ? s.radius : 130.0f;
    const int outer = static_cast<int>(s.arcSpeed * (1.0f + 0.5f * TRACK_WIDTH_MM / radius));
    printf("%-4s cruise %3d accel %4d arc %3d r %3d chain %d outer %3d | clean %2d/%2d (touched "
           "%2d) |",
           s.arcs ? "arcs" : "stop", static_cast<int>(s.cruise), static_cast<int>(s.accel),
           s.arcs ? static_cast<int>(s.arcSpeed) : 0, static_cast<int>(s.radius), s.chain,
           s.arcs ? outer : 0, ok, mazes, touched);
    if (ok > 0) {
        const long ms = total * CONTROL_LOOP_PERIOD_MS / ok;
        printf(" mean %3ld.%02ld s worst %3u.%02u s | arcs %2d pivots %2d per run\n", ms / 1000,
               (ms % 1000) / 10, static_cast<unsigned>(worst * CONTROL_LOOP_PERIOD_MS / 1000),
               static_cast<unsigned>((worst * CONTROL_LOOP_PERIOD_MS % 1000) / 10), arcs / ok,
               turns / ok);
    } else {
        printf(" no clean run\n");
    }
}

// ---- The whole course: Section A, the line and the ramp, Section B ----------------------------
// Two worlds, as the host has them: Section A's maze with its strip, gap and line out; then Section
// B's line from its far end, the ramp, the entry tile and the maze. The time is the sum.

static MissionManager g_exA[MAX_MAZES];

static void arenaA(World &w, const Maze &m, int facing)
{
    w.arena.layout = world::Layout{254.0f, 267.0f, m.seed};
    world::randomSectionA(w, m.corner, m.opening, m.seed);
    w.start(2, 1, facing);
}

static bool exploreA(MissionManager &ms, const Maze &m, int facing)
{
    World w;
    arenaA(w, m, facing);
    begin(ms);
    MissionParams p = missionParams();
    p.parts = PartRange{Part::AExplore, Part::AExit};
    return run(w, ms, p, 2 * RUN_TICKS).finished;
}

struct Course {
    bool ok = false;
    bool touched = false;
    uint32_t partA[7] = {};
    uint32_t partB[7] = {};
    int arcs = 0;
    int pivots = 0;
};

static bool touchedWall(const World &w)
{
    return w.plant.contactMs > 0 || w.metrics.minNoseMm < model::NOSE_MM - 1.0f;
}

static Course courseRun(const MissionManager &exA, const MissionManager &exB, const Maze &m,
                        int facing, const Setting &s)
{
    Course c;
    {
        World w;
        arenaA(w, m, facing);
        MissionManager &ms = g_kept;
        begin(ms);
        ms.explore.map = exA.explore.map;
        ms.explore.map.pos = StoreMapA::kStart;
        ms.explore.map.heading = maze::Dir::North;
        ms.exploreB.map = exB.exploreB.map; // a kept run needs both maps
        StoredMarker marker;
        marker.known = true;
        marker.tile = exA.marker.tile;
        marker.exitKnown = true;
        marker.exit = static_cast<uint8_t>(exA.marker.exitDir);
        StoredRun r;
        r.finishKnown = true;
        r.finish = exB.sectionB.finish;
        if (!keptRunAdopt(ms, marker, r)) {
            return c;
        }
        MissionParams p = fastParams(s);
        p.parts = PartRange{Part::AExit, Part::Line};
        g_partTicks = c.partA;
        const Outcome o = run(w, ms, p, RUN_TICKS);
        g_partTicks = nullptr;
        c.touched = touchedWall(w);
        c.arcs += ms.explore.arcs;
        c.pivots += ms.explore.turns;
        if (!o.finished) {
            return c;
        }
    }
    {
        World w;
        arena(w, m);
        world::startOnLine(w);
        int fi = 0;
        int fj = 0;
        findFinish(w, fi, fj);
        MissionManager &ms = g_kept;
        begin(ms);
        ms.exploreB.map = exB.exploreB.map;
        ms.exploreB.map.pos = SectionBMap::kStart;
        ms.exploreB.map.heading = maze::Dir::North;
        ms.sectionB.finish = exB.sectionB.finish;
        ms.sectionB.finishKnown = true;
        ms.sectionB.proved = exB.sectionB.proved;
        MissionParams p = fastParams(s);
        p.parts = PartRange{Part::Line, Part::BExplore};
        g_partTicks = c.partB;
        const Outcome o = run(w, ms, p, RUN_TICKS);
        g_partTicks = nullptr;
        c.touched = c.touched || touchedWall(w);
        c.arcs += ms.exploreB.arcs;
        c.pivots += ms.exploreB.turns;
        c.ok =
            o.finished && w.cellI() == fi && w.cellJ() == fj && w.offsetFromTileMm(fi, fj) < 40.0f;
    }
    return c;
}

static void printSeconds(const char *label, long ticks)
{
    const long ms = ticks * CONTROL_LOOP_PERIOD_MS;
    printf("  %-34s %3ld.%02ld s\n", label, ms / 1000, (ms % 1000) / 10);
}

static int courseMain(int want)
{
    static Maze mazes[MAX_MAZES];
    static int facings[MAX_MAZES];
    int n = 0;
    int skipped = 0;
    for (uint32_t seed = 1; n < want && seed < 600; ++seed) {
        Maze m;
        m.seed = seed;
        m.corner = static_cast<int>(seed % 4);
        m.opening = static_cast<int>(seed & 1);
        const int facing = static_cast<int>((seed / 2) % 4);
        if (exploreA(g_exA[n], m, facing) && exploreB(g_explored[n], m)) {
            mazes[n] = m;
            facings[n] = facing;
            ++n;
        } else {
            ++skipped;
        }
    }
    printf("%d courses explored (%d skipped: the exploring did not finish)\n", n, skipped);

    const Setting pivots; // 250 mm/s, every corner a stop and a pivot
    Setting arcs;         // arcs and the faster straights, as the fast run is set
    arcs.arcs = true;
    arcs.cruise = 350.0f;
    arcs.accel = 600.0f;
    arcs.arcSpeed = 175.0f;
    arcs.radius = 100.0f;
    arcs.chain = 8;
    Setting held = arcs; // and the line's speed held by the distance loop
    held.lineHold = true;
    const Setting *settings[3] = {&pivots, &arcs, &held};
    const char *names[3] = {"250 mm/s, stop and pivot, line open loop",
                            "arcs (350 straights, 175 arcs, r 100), line open loop",
                            "arcs, and the line speed held"};
    for (int k = 0; k < 3; ++k) {
        long a = 0, aLine = 0, bLine = 0, bEntry = 0, b = 0, total = 0, worst = 0;
        int ok = 0, touched = 0, arcs = 0, pivots = 0;
        for (int i = 0; i < n; ++i) {
            const Course c = courseRun(g_exA[i], g_explored[i], mazes[i], facings[i], *settings[k]);
            touched += c.touched ? 1 : 0;
            if (!c.ok || c.touched) {
                continue;
            }
            ++ok;
            a += c.partA[static_cast<int>(Part::AExit)];
            aLine += c.partA[static_cast<int>(Part::Line)];
            bLine += c.partB[static_cast<int>(Part::Line)];
            bEntry += c.partB[static_cast<int>(Part::BEntry)];
            b += c.partB[static_cast<int>(Part::BExplore)];
            long t = 0;
            for (int j = 0; j < 7; ++j) {
                t += c.partA[j] + c.partB[j];
            }
            total += t;
            worst = t > worst ? t : worst;
            arcs += c.arcs;
            pivots += c.pivots;
        }
        printf("%s\n  clean %d/%d (touched a wall %d)\n", names[k], ok, n, touched);
        if (ok > 0) {
            printSeconds("Section A maze (start to marker)", a / ok);
            printSeconds("Section A strip, gap, line out", aLine / ok);
            printSeconds("Section B line and ramp", bLine / ok);
            printSeconds("Section B entry tile", bEntry / ok);
            printSeconds("Section B maze (entry to finish)", b / ok);
            printSeconds("WHOLE COURSE, mean", total / ok);
            printSeconds("WHOLE COURSE, slowest", worst);
            printf("  arcs %d, pivots %d per course\n", arcs / ok, pivots / ok);
        }
    }
    return 0;
}

int main(int argc, char **argv)
{
    int want = argc > 1 ? atoi(argv[1]) : 12;
    want = want > MAX_MAZES ? MAX_MAZES : (want < 1 ? 1 : want);
    if (argc > 2 && strcmp(argv[2], "course") == 0) {
        return courseMain(want);
    }
    int settings = 0;
    if (argc > 2 && strcmp(argv[2], "one") == 0 && argc >= 9) {
        Setting s;
        s.arcs = atoi(argv[3]) != 0;
        s.cruise = static_cast<float>(atoi(argv[4]));
        s.accel = static_cast<float>(atoi(argv[5]));
        s.arcSpeed = static_cast<float>(atoi(argv[6]));
        s.radius = static_cast<float>(atoi(argv[7]));
        s.chain = atoi(argv[8]);
        g_settings[settings++] = s;
    } else {
        settings = addGrid();
    }

    int mazes = 0;
    const uint32_t first =
        getenv("ARC_FIRST") ? static_cast<uint32_t>(atoi(getenv("ARC_FIRST"))) : 1;
    for (uint32_t seed = first; mazes < want && seed < first + 400; ++seed) {
        Maze m;
        m.seed = seed;
        m.corner = static_cast<int>(seed % 4);
        m.opening = static_cast<int>(seed & 1);
        if (exploreB(g_explored[mazes], m)) {
            g_mazes[mazes++] = m;
        }
    }
    printf("%d mazes explored\n", mazes);

    static Outcome res[MAX_MAZES];
    for (int k = 0; k < settings; ++k) {
        for (int i = 0; i < mazes; ++i) {
            res[i] = fastRun(g_explored[i], g_mazes[i], g_settings[k]);
            if (settings == 1) {
                printf("  maze %2d seed %3u: %s fault %d %u ticks arcs %d pivots %d%s\n", i,
                       static_cast<unsigned>(g_mazes[i].seed),
                       res[i].finished ? "finished" : "NOT finished", res[i].fault,
                       static_cast<unsigned>(res[i].ticks), res[i].arcs, res[i].turns,
                       res[i].touched ? " TOUCHED A WALL" : "");
            }
        }
        report(g_settings[k], mazes, res);
    }
    return 0;
}
