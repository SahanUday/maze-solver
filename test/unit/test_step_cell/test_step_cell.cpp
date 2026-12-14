// ============================================================================
//  test_step_cell.cpp  --  StepCell in a corridor along +x: side walls at +-HALF mm, a front wall
//  at wallX.
// ============================================================================

#include <initializer_list>
#include <unity.h>

#include "mission/StepCell.h"
#include "../../support/sim.h"

constexpr uint16_t DT_MS = 10;
constexpr float DT_S = 0.01f;
constexpr float HALF = 120.0f;

struct World {
    bool leftWall = true;
    bool rightWall = true;
    float wallX = -1.0f;        // front wall along the track; < 0 = open ahead
    bool echo = true;           // false: no sensor hears anything
    float frontJitterMm = 0.0f; // the front alternates +- this, a new value every 60 ms
    int glitchTick = -1;        // the front reads glitchMm on this one tick
    float frontDeadMm = 0.0f;   // no front echo when the wall is nearer than this (the dead zone)
    int echoFromTick = 0;       // no front echo before this tick
    uint16_t glitchMm = 40;
    // Side walls that end or begin: the left wall is there only before leftEndX and from
    // leftAgainX on; < 0 = no such point.
    float leftEndX = -1.0f;
    float leftAgainX = -1.0f;
};

struct Rig {
    Sim sim;
    MotionControl mc;
    MotionControlParams cp = simControlParams();
    StepCellParams p;
    World world;
    StepCell sc;
    int ticks = 0;

    Rig()
    {
        p.plan = simPlanParams();
        p.plan.patienceMs = 5000;
        p.wall.sideMm = 200;
        p.wall.frontMm = 280;
        p.wall.centerDistMm = 120;
        p.wall.kp = 0.3f;
        p.wall.steerMaxDeg = 15.0f;
        p.pitchMm = 250.0f;
        p.cruiseMmS = 300.0f;
        p.sampleLeadMm = 60.0f;
        p.sampleWindowMm = 30.0f;
        p.frontStopMm = 125.0f;
        p.snapMm = 100.0f;
    }

    WallView view() const
    {
        RobotState s;
        s.usValid = world.echo ? 0x07 : 0x00;
        if (world.wallX >= 0.0f && world.wallX - sim.distMm < world.frontDeadMm) {
            s.usValid &= static_cast<uint8_t>(~0x01);
        }
        if (ticks < world.echoFromTick) {
            s.usValid &= static_cast<uint8_t>(~0x01);
        }
        const float jitter = ((ticks / 6) % 2 != 0) ? world.frontJitterMm : -world.frontJitterMm;
        s.distFrontMm = static_cast<uint16_t>(
            world.wallX >= 0.0f ? world.wallX - sim.distMm + jitter : 2000.0f);
        if (ticks == world.glitchTick) {
            s.distFrontMm = world.glitchMm;
        }
        bool left = world.leftWall;
        if (world.leftEndX >= 0.0f && sim.distMm >= world.leftEndX &&
            (world.leftAgainX < 0.0f || sim.distMm < world.leftAgainX)) {
            left = false;
        }
        // Each tick a fresh reading: it wobbles by a millimetre, as an echo does.
        const float wobble = (ticks % 2 != 0) ? 1.0f : 0.0f;
        s.distLeftMm = static_cast<uint16_t>((left ? HALF - sim.yMm : 400.0f) + wobble);
        s.distRightMm = static_cast<uint16_t>(world.rightWall ? HALF + sim.yMm : 400.0f);
        return wallView(s, p.wall);
    }

    void begin(float headingRef = 0.0f)
    {
        stepCellBegin(sc, p, sim.feedback(), headingRef);
    }

    MoveStatus tick()
    {
        MotionTarget t;
        const MoveStatus st = stepCellStep(sc, p, sim.feedback(), view(), DT_MS, t);
        ++ticks;
        sim.step(motionControlStep(mc, cp, t, sim.feedback(), DT_MS), DT_S);
        return st;
    }
};

static int asInt(MoveStatus s)
{
    return static_cast<int>(s);
}

// How one move ended: the status, and how far it ever ran backwards.
struct Ran {
    MoveStatus st = MoveStatus::Running;
    float backtrackMm = 0.0f;
};

static Ran runMove(Rig &r, int maxTicks = 1200)
{
    Ran ran;
    float last = r.sim.distMm;
    for (int i = 0; i < maxTicks && ran.st == MoveStatus::Running; ++i) {
        ran.st = r.tick();
        ran.backtrackMm = fmaxf(ran.backtrackMm, last - r.sim.distMm);
        last = r.sim.distMm;
    }
    return ran;
}

static void untilWallsReady(Rig &r)
{
    for (int i = 0; i < 600 && !r.sc.wallsReady; ++i) {
        r.tick();
    }
    TEST_ASSERT_TRUE(r.sc.wallsReady);
}

// One tile of 250 mm with the front stop 125 mm: where the move ends for what the front says.
static void test_the_front_decides_where_the_move_stops()
{
    static const struct {
        void (*set)(Rig &);
        float atMm, tolMm;
        bool blocked;
        const char *why;
    } rows[] = {
        {[](Rig &) {}, 250, 3, false, "open ahead: the pitch"},
        {[](Rig &r) { r.world.wallX = 385; }, 260, 3, false, "the wall corrects 10 mm of drift"},
        {[](Rig &r) { r.world.wallX = 575; }, 250, 3, false, "200 mm is no correction"},
        {[](Rig &r) {
             r.world.wallX = 265; // seen at the start, well before the centre
             r.p.sampleLeadMm = r.p.sampleWindowMm = 0;
         },
         140, 6, false, "a nearer wall, without reversing"},
        {[](Rig &r) { r.world.wallX = 180; }, 55, 8, true, "a wall that stays"},
        {[](Rig &r) { r.world.wallX = 100; }, 0, 5, true, "already inside the stop distance"},
        {[](Rig &r) {
             r.world.wallX = 100;
             r.world.frontDeadMm = 140;
         },
         0, 3, true, "begun in the sensor's dead zone"},
        {[](Rig &r) { r.world.echoFromTick = 15; }, 250, 3, false, "the first echo is late"},
        {[](Rig &r) {
             r.world.echoFromTick = 100000;
             r.p.blindMs = 0;
         },
         250, 3, false, "a dead front sensor, waiting turned off"},
    };
    for (const auto &row : rows) {
        Rig r;
        row.set(r);
        r.begin();
        const Ran ran = runMove(r);
        TEST_ASSERT_EQUAL_MESSAGE(asInt(MoveStatus::Done), asInt(ran.st), row.why);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(row.tolMm, row.atMm, r.sim.distMm, row.why);
        TEST_ASSERT_EQUAL_MESSAGE(row.blocked, r.sc.blocked, row.why);
        TEST_ASSERT_TRUE_MESSAGE(ran.backtrackMm < 1.0f, row.why);
    }
}

// Nothing heard in front: the move is held, and blocks. A way known to be open (a side sensor
// measured it) goes anyway: the silence is an exit with nothing beyond, not a wall.
static void test_a_silent_front_blocks_unless_the_way_is_known_open()
{
    for (const bool openAhead : {false, true}) {
        Rig r;
        r.world.echoFromTick = 100000;
        r.begin();
        r.sc.openAhead = openAhead;
        for (int i = 0; i < 14; ++i) {
            r.tick();
        }
        TEST_ASSERT_EQUAL(openAhead, r.sim.distMm >= 0.5f); // otherwise it waits for an echo
        const Ran ran = runMove(r, 600);
        TEST_ASSERT_EQUAL(!openAhead, r.sc.blocked);
        if (openAhead) {
            TEST_ASSERT_EQUAL(asInt(MoveStatus::Done), asInt(ran.st));
            TEST_ASSERT_FLOAT_WITHIN(3.0f, 250.0f, r.sim.distMm);
        }
    }
}

// 110 and 119 mm alternated at a dead end on the robot: the stop target must hold still.
static void test_the_stop_target_does_not_follow_a_jittery_front_reading()
{
    Rig r;
    r.world.wallX = 250.0f + 125.0f;
    r.world.frontJitterMm = 4.5f;
    r.begin();
    r.sim.distMm = 247.0f; // standing at the wall
    float lo = 1e9f;
    float hi = -1e9f;
    for (int i = 0; i < 300; ++i) {
        MotionTarget t;
        stepCellStep(r.sc, r.p, r.sim.feedback(), r.view(), DT_MS, t);
        ++r.ticks;
        if (i >= 60) { // after the first few readings
            lo = r.sc.straight.targetMm < lo ? r.sc.straight.targetMm : lo;
            hi = r.sc.straight.targetMm > hi ? r.sc.straight.targetMm : hi;
        }
    }
    TEST_ASSERT_TRUE(hi - lo < 4.0f); // unfiltered it swings by 9 mm
}

// One stray near echo in an open cell neither shortens the stop nor reverses the robot.
static void test_one_stray_near_echo_does_not_move_the_stop()
{
    for (int glitch : {40, 55, 70, 85, 100}) {
        Rig r;
        r.world.glitchTick = glitch;
        r.begin();
        MoveStatus st = MoveStatus::Running;
        float last = 0.0f;
        float backtrack = 0.0f;
        for (int i = 0; i < 600 && st == MoveStatus::Running; ++i) {
            st = r.tick();
            backtrack = last - r.sim.distMm > backtrack ? last - r.sim.distMm : backtrack;
            last = r.sim.distMm;
        }
        TEST_ASSERT_EQUAL(asInt(MoveStatus::Done), asInt(st));
        TEST_ASSERT_FLOAT_WITHIN(3.0f, 250.0f, r.sim.distMm);
        TEST_ASSERT_TRUE(backtrack < 1.0f);
        TEST_ASSERT_FALSE(r.sc.blocked);
    }
}

static void test_a_move_that_cannot_start_is_stuck()
{
    Rig r;
    r.p.plan.accelMmS2 = 0.0f;
    r.p.plan.patienceMs = 200;
    r.begin();
    MoveStatus st = MoveStatus::Running;
    for (int i = 0; i < 100 && st == MoveStatus::Running; ++i) {
        st = r.tick();
    }
    TEST_ASSERT_EQUAL(asInt(MoveStatus::Stuck), asInt(st));
}

// A wall the verdict missed is still stopped for in time, even if the sensor then goes quiet.
static void test_a_wall_the_verdict_missed_is_stopped_for_at_the_stop_point()
{
    static const struct {
        float deadMm, tolMm;
    } rows[] = {{0.0f, 8.0f}, {190.0f, 12.0f}}; // blind from before the safety trigger
    for (const auto &row : rows) {
        Rig r;
        r.world.wallX = 250.0f + 125.0f;
        r.world.frontDeadMm = row.deadMm;
        r.begin();
        MoveStatus st = MoveStatus::Running;
        bool answered = false;
        for (int i = 0; i < 1200 && st == MoveStatus::Running; ++i) {
            if (r.sc.wallsReady && !answered) {
                stepCellContinue(r.sc, r.p); // the caller drives on regardless of the wall
                answered = true;
            }
            st = r.tick();
        }
        TEST_ASSERT_EQUAL(asInt(MoveStatus::Done), asInt(st));
        TEST_ASSERT_FLOAT_WITHIN(row.tolMm, 125.0f, 375.0f - r.sim.distMm);
    }
}

static void test_walls_are_ready_before_the_centre()
{
    Rig r;
    r.world.rightWall = false;
    r.world.wallX = 250.0f + 125.0f; // front wall of the next cell
    r.begin();
    float readyAt = -1.0f;
    int readyCount = 0;
    for (int i = 0; i < 600; ++i) {
        const bool before = r.sc.wallsReady;
        if (r.tick() != MoveStatus::Running) {
            break;
        }
        if (r.sc.wallsReady && !before) {
            readyAt = r.sim.distMm;
            ++readyCount;
        }
    }
    TEST_ASSERT_EQUAL(1, readyCount);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 250.0f - 60.0f, readyAt);
    TEST_ASSERT_TRUE(r.sc.walls.front);
    TEST_ASSERT_TRUE(r.sc.walls.left);
    TEST_ASSERT_FALSE(r.sc.walls.right);
    TEST_ASSERT_FALSE(r.sc.walls.unreliable);
    TEST_ASSERT_TRUE(r.sc.walls.frontHeard);
    TEST_ASSERT_TRUE(r.sc.walls.leftHeard);
    TEST_ASSERT_TRUE(r.sc.walls.rightHeard);
}

static void test_open_front_is_reported_open()
{
    Rig r;
    r.begin();
    untilWallsReady(r);
    TEST_ASSERT_FALSE(r.sc.walls.front);
}

static void test_continue_drives_through_and_samples_the_next_cell()
{
    Rig r;
    r.world.rightWall = false;
    r.begin();
    untilWallsReady(r);
    TEST_ASSERT_TRUE(r.sc.walls.left);
    stepCellContinue(r.sc, r.p); // front is open: go on
    TEST_ASSERT_FALSE(r.sc.wallsReady);
    TEST_ASSERT_FALSE(r.sc.walls.left); // the cell left behind is cleared
    TEST_ASSERT_FALSE(r.sc.blocked);
    float slowestAtCentre = 1e9f;
    int ready = 0;
    MoveStatus st = MoveStatus::Running;
    for (int i = 0; i < 1200 && st == MoveStatus::Running; ++i) {
        const bool before = r.sc.wallsReady;
        st = r.tick();
        ready += r.sc.wallsReady && !before;
        if (r.sim.distMm > 220.0f && r.sim.distMm < 280.0f) {
            slowestAtCentre = fminf(slowestAtCentre, r.sim.speedMmS);
        }
    }
    TEST_ASSERT_EQUAL(1, ready);
    TEST_ASSERT_EQUAL(asInt(MoveStatus::Done), asInt(st));
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 500.0f, r.sim.distMm);
    TEST_ASSERT_TRUE(slowestAtCentre > 150.0f); // rolled through the first centre
}

static void test_silent_sensors_read_as_walls_and_unreliable()
{
    Rig r;
    r.world.echo = false;
    r.begin();
    for (int i = 0; i < 600 && !r.sc.wallsReady; ++i) {
        r.tick();
    }
    TEST_ASSERT_TRUE(r.sc.wallsReady);
    TEST_ASSERT_TRUE(r.sc.walls.front);
    TEST_ASSERT_TRUE(r.sc.walls.left);
    TEST_ASSERT_TRUE(r.sc.walls.right);
    TEST_ASSERT_TRUE(r.sc.walls.unreliable);
    TEST_ASSERT_FALSE(r.sc.walls.frontHeard);
    TEST_ASSERT_FALSE(r.sc.walls.leftHeard);
    TEST_ASSERT_FALSE(r.sc.walls.rightHeard);
}

static void test_only_the_silent_sensor_is_not_heard()
{
    Rig r;
    r.world.wallX = 250.0f + 125.0f;
    r.world.frontDeadMm = 1000.0f; // the front hears nothing at any distance
    r.p.blindMs = 0;               // go on by the odometer
    r.begin();
    for (int i = 0; i < 600 && !r.sc.wallsReady; ++i) {
        r.tick();
    }
    TEST_ASSERT_TRUE(r.sc.wallsReady);
    TEST_ASSERT_FALSE(r.sc.walls.frontHeard);
    TEST_ASSERT_TRUE(r.sc.walls.front); // reported as a wall, the safe answer
    TEST_ASSERT_TRUE(r.sc.walls.leftHeard);
    TEST_ASSERT_TRUE(r.sc.walls.rightHeard);
    TEST_ASSERT_TRUE(r.sc.walls.unreliable);
}

static void test_verdict_follows_the_majority()
{
    uint8_t mostlyOpen[3] = {1, 5, 0};
    uint8_t mostlyWall[3] = {5, 1, 0};
    uint8_t tie[3] = {2, 2, 0};
    uint8_t onlyOpen[3] = {0, 3, 0};
    uint8_t nothing[3] = {0, 0, 0};
    bool unreliable = false;
    TEST_ASSERT_FALSE(step_detail::verdict(mostlyOpen, unreliable));
    TEST_ASSERT_TRUE(step_detail::verdict(mostlyWall, unreliable));
    TEST_ASSERT_TRUE(step_detail::verdict(tie, unreliable)); // a tie errs toward wall
    TEST_ASSERT_FALSE(step_detail::verdict(onlyOpen, unreliable));
    TEST_ASSERT_TRUE(step_detail::verdict(nothing, unreliable));
    TEST_ASSERT_FALSE(unreliable);
    uint8_t someSilent[3] = {0, 3, 1};
    step_detail::verdict(someSilent, unreliable);
    TEST_ASSERT_FALSE(unreliable); // a missed echo among heard ones is not a silent sensor
    uint8_t allSilent[3] = {0, 0, 3};
    step_detail::verdict(allSilent, unreliable);
    TEST_ASSERT_TRUE(unreliable);
}

static void test_vote_counters_saturate()
{
    uint8_t v[3] = {255, 0, 0};
    step_detail::vote(v, true, true);
    TEST_ASSERT_EQUAL_UINT8(255, v[0]);
}

static void test_centres_on_whichever_side_walls_there_are()
{
    static const struct {
        bool right;
        float startMm; // + = left of centre
    } rows[] = {{true, 25.0f}, {false, -20.0f}};
    for (const auto &row : rows) {
        Rig r;
        r.world.rightWall = row.right;
        r.sim.yMm = row.startMm;
        r.p.pitchMm = 1000.0f;
        r.begin();
        for (int i = 0; i < 400; ++i) {
            r.tick();
        }
        TEST_ASSERT_FLOAT_WITHIN(6.0f, 0.0f, r.sim.yMm);
    }
}

static void test_no_walls_holds_the_gyro_heading()
{
    Rig r;
    r.world.leftWall = false;
    r.world.rightWall = false;
    r.sim.headingDeg = 5.0f;
    r.begin(0.0f);
    for (int i = 0; i < 100; ++i) {
        r.tick();
    }
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, r.sim.headingDeg);
}

// The next cell keeps the bias while the heading reference is the same; a turn drops it.
static void test_the_wall_bias_survives_into_the_next_cell_but_not_a_turn()
{
    for (const float headingDeg : {0.0f, 90.0f}) {
        Rig r;
        r.sc.steer.biasDeg = 2.0f;
        r.sc.steer.anchored = true;
        r.sc.steer.anchorDeg = 0.0f;
        r.sim.headingDeg = headingDeg;
        r.begin(headingDeg);
        r.tick();
        TEST_ASSERT_FLOAT_WITHIN(0.1f, headingDeg == 0.0f ? 2.0f : 0.0f, r.sc.steer.biasDeg);
    }
}

// The steer's bias is handed back beside a wall; not without one, nor over snapMaxDeg.
static void test_the_learned_bias_is_handed_back_as_a_heading_fix()
{
    static const struct {
        bool left, right;
        float errorDeg;
        bool fixed;
        const char *why;
    } rows[] = {{true, true, 5, true, "both walls"},
                {true, false, 5, true, "one wall"},
                {false, false, 5, false, "no wall"},
                {true, true, 9, false, "too big to be the gyro"}};
    for (const auto &row : rows) {
        Rig r;
        r.world.leftWall = row.left;
        r.world.rightWall = row.right;
        r.sim.gyroOffsetDeg = row.errorDeg; // the gyro reads this much more than the true heading
        r.sim.headingDeg = row.errorDeg;
        r.p.pitchMm = 3000.0f;
        r.begin();
        float taken = 0.0f;
        for (int i = 0; i < 1500; ++i) {
            r.tick();
            const float f = stepCellTakeHeadingFix(r.sc);
            r.sim.headingDeg -= f;
            r.sim.gyroOffsetDeg -= f;
            taken += f;
        }
        if (row.fixed) {
            TEST_ASSERT_TRUE_MESSAGE(taken > 3.0f, row.why);
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(2.0f, 0.0f, r.sim.gyroOffsetDeg, row.why);
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(6.0f, 0.0f, r.sim.yMm, row.why);
        } else {
            TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0.0f, taken, row.why);
        }
    }
}

static void test_cells_covered_come_from_the_odometer()
{
    Rig r;
    r.begin();
    r.sim.distMm = 100.0f;
    TEST_ASSERT_EQUAL(0, stepCellCells(r.sc, r.p, r.sim.feedback()));
    r.sim.distMm = 130.0f;
    TEST_ASSERT_EQUAL(1, stepCellCells(r.sc, r.p, r.sim.feedback()));
    stepCellContinue(r.sc, r.p);
    r.sim.distMm = -130.0f; // backwards counts too
    TEST_ASSERT_EQUAL(-1, stepCellCells(r.sc, r.p, r.sim.feedback()));
}

static void test_a_blocked_move_can_resume_to_its_planned_centre()
{
    Rig r;
    r.begin();
    r.sim.distMm = 100.0f; // stopped short by a stray pair of echoes
    stepCellResume(r.sc, r.p, r.sim.feedback(), 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 250.0f, r.sc.straight.targetMm);
    TEST_ASSERT_FALSE(r.sc.blocked);
    r.sim.distMm = 249.0f;
    TEST_ASSERT_EQUAL(1,
                      stepCellCells(r.sc, r.p, r.sim.feedback())); // counted from the first begin
}

// A reverse covers what the last move drove, per tile still to go back, no more than the limit
// over the pitch.
static void test_a_reverse_is_as_long_as_the_tiles_driven()
{
    const struct {
        float drivenMm; // from the move's start to where it stands
        uint8_t tiles;
        float endMm; // from the move's start
    } cases[] = {
        {262.0f, 1, 0.0f},    // a tile that is not the pitch: back to where it began
        {750.0f, 3, 500.0f},  // one tile of three
        {320.0f, 1, 40.0f},   // wheels slipped on the way in: no longer than pitch + limit
        {190.0f, 1, 0.0f},    // a short move: not taken back past where it began
        {100.0f, 0, -150.0f}, // no tile counted: the pitch
    };
    for (const auto &c : cases) {
        Rig r;
        r.p.backMaxOverMm = 30.0f;
        r.begin();
        r.sim.distMm = c.drivenMm;
        stepCellBeginBack(r.sc, r.p, r.sim.feedback(), 0.0f, c.tiles);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, c.endMm, r.sc.straight.targetMm);
    }
}

// Drives the reverse in progress to its end.
static MoveStatus backToTheEnd(Rig &r)
{
    MoveStatus st = MoveStatus::Running;
    for (int i = 0; i < 1500 && st == MoveStatus::Running; ++i) {
        MotionTarget t;
        st = stepCellBackStep(r.sc, r.p, r.sim.feedback(), r.view(), DT_MS, t);
        ++r.ticks;
        r.sim.step(motionControlStep(r.mc, r.cp, t, r.sim.feedback(), DT_MS), DT_S);
    }
    return st;
}

// Backing, the side walls bring a robot that is off to one side back toward the middle; with none
// in view the gyro holds the heading and it stays where it was.
static void test_a_reverse_centres_between_the_walls_in_view()
{
    const struct {
        bool left, right;
        float startMm; // off the middle, + = left
        bool centres;
    } cases[] = {{true, true, 15.0f, true},
                 {true, true, -15.0f, true},
                 {true, false, 15.0f, true},
                 {false, true, -15.0f, true},
                 {false, false, 15.0f, false}};
    for (const auto &c : cases) {
        Rig r;
        r.world.leftWall = c.left;
        r.world.rightWall = c.right;
        r.begin();
        r.sim.distMm = 250.0f;
        r.sim.yMm = c.startMm;
        stepCellBeginBack(r.sc, r.p, r.sim.feedback(), 0.0f, 1);
        TEST_ASSERT_EQUAL(asInt(MoveStatus::Done), asInt(backToTheEnd(r)));
        TEST_ASSERT_FLOAT_WITHIN(3.0f, 0.0f, r.sim.distMm);
        if (c.centres) {
            TEST_ASSERT_TRUE(fabsf(r.sim.yMm) < fabsf(c.startMm) - 2.0f);
        } else {
            TEST_ASSERT_FLOAT_WITHIN(1.0f, c.startMm, r.sim.yMm);
        }
    }
}

// Three tiles back with the gyro frame off: the walls teach the error, so the robot comes back to
// the middle instead of settling beside it.
static void test_a_long_reverse_learns_the_heading_error()
{
    for (const float errorDeg : {4.0f, -4.0f}) {
        Rig r;
        r.p.wall.ki = 0.2f;
        r.sim.gyroOffsetDeg = errorDeg;
        r.sim.headingDeg = errorDeg;
        r.begin();
        r.sim.distMm = 750.0f;
        stepCellBeginBack(r.sc, r.p, r.sim.feedback(), 0.0f, 1);
        r.sc.straight.targetMm = 0.0f; // the whole way, past the one-tile limit
        float worst = 0.0f;
        MoveStatus st = MoveStatus::Running;
        for (int i = 0; i < 1500 && st == MoveStatus::Running; ++i) {
            MotionTarget t;
            st = stepCellBackStep(r.sc, r.p, r.sim.feedback(), r.view(), DT_MS, t);
            r.sim.step(motionControlStep(r.mc, r.cp, t, r.sim.feedback(), DT_MS), DT_S);
            worst = fmaxf(worst, fabsf(r.sim.yMm));
        }
        TEST_ASSERT_EQUAL(asInt(MoveStatus::Done), asInt(st));
        TEST_ASSERT_TRUE(worst < 20.0f);
        TEST_ASSERT_FLOAT_WITHIN(1.5f, errorDeg, r.sc.steer.biasDeg);
    }
}

// ---- Tile boundaries from the side walls ------------------------------------------------------

// The edge maths with the sensor on the axle, an ideal beam and no median delay: the boundary is
// where the reading changed.
static void exactEdges(Rig &r)
{
    r.p.sideForwardMm = 0.0f;
    r.p.edgeBeamTan = 0.0f;
    r.p.echoMs = 0.0f;
    r.p.edge = EdgeParams{200, 290, 2};
    r.p.edgeGateMm = 70.0f;
}

// A wall that ends at 140, not 125, says the centre is at 265. An edge far from where the boundary
// was expected is something else, and with the gate at 0 the pitch alone is used.
static void test_a_side_wall_that_ends_moves_the_centre_onto_the_boundary()
{
    static const struct {
        float edgeAtMm, gateMm, stopMm;
        int boundaries;
        const char *why;
    } rows[] = {{140, 70, 265, 1, "the boundary"},
                {40, 70, 250, 0, "far from the expected boundary"},
                {140, 0, 250, 0, "boundaries turned off"}};
    for (const auto &row : rows) {
        Rig r;
        exactEdges(r);
        r.p.edgeGateMm = row.gateMm;
        r.world.leftEndX = row.edgeAtMm;
        r.begin();
        TEST_ASSERT_EQUAL_MESSAGE(asInt(MoveStatus::Done), asInt(runMove(r, 1500).st), row.why);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(4.0f, row.stopMm, r.sim.distMm, row.why);
        TEST_ASSERT_EQUAL_MESSAGE(row.boundaries, r.sc.boundaries, row.why);
        TEST_ASSERT_EQUAL_MESSAGE(1, stepCellCells(r.sc, r.p, r.sim.feedback()), row.why);
    }
}

// An arc is entered 100 mm short of the corner tile's centre, less its late start: a side edge
// moves the entry, and the move still arrives rolling.
static void test_a_side_edge_moves_the_entry_of_an_arc()
{
    for (const float late : {0.0f, 15.0f}) {
        Rig r;
        exactEdges(r);
        r.p.arc = ArcParams{true, 175.0f, 100.0f, 8};
        r.p.arc.entryLateMm = late;
        r.p.sampleLeadMm = 10.0f; // the walls are sampled after the edge
        r.world.leftEndX = 110.0f;
        stepCellBeginToArc(r.sc, r.p, r.sim.feedback(), 0.0f);
        runMove(r);
        TEST_ASSERT_FLOAT_WITHIN(4.0f, 135.0f + late, r.sc.straight.targetMm); // 110 + 125 - 100
        TEST_ASSERT_EQUAL_FLOAT(175.0f, r.sc.straight.vEndMmS);
    }
}

// Between two arcs with no straight, the leg is the arc's late start: none, or that much.
static void test_the_leg_between_two_arcs_is_the_late_start()
{
    for (const float late : {0.0f, 15.0f}) {
        Rig r;
        r.p.arc = ArcParams{true, 300.0f, 0.0f, 8}; // half the pitch: corners touch
        r.p.arc.entryLateMm = late;
        stepCellBeginAfterArc(r.sc, r.p, r.sim.feedback(), 500.0f, 500.0f, 300.0f, 0.0f,
                              stepCellArcRadius(r.sc, r.p), true);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 500.0f + late, r.sc.straight.targetMm);
    }
    // An arc after an arc has its own speed and late start; one after a tile of straight has not.
    Rig r;
    r.p.cruiseMmS = 650.0f;
    r.p.arc = ArcParams{true, 475.0f, 0.0f, 8};
    r.p.arc.entryLateMm = 35.0f;
    r.p.arc.chainSpeedMmS = 450.0f;
    r.p.arc.chainEntryLateMm = 25.0f;
    stepCellBeginAfterArc(r.sc, r.p, r.sim.feedback(), 500.0f, 500.0f, 450.0f, 0.0f,
                          stepCellArcRadius(r.sc, r.p), true);
    TEST_ASSERT_EQUAL_FLOAT(450.0f, r.sc.straight.vEndMmS);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 525.0f, r.sc.straight.targetMm);
    stepCellBegin(r.sc, r.p, r.sim.feedback(), 0.0f);
    stepCellContinueToArc(r.sc, r.p);
    TEST_ASSERT_EQUAL_FLOAT(475.0f, r.sc.straight.vEndMmS);
}

// The next arc allows for the robot being off the centre line: as both walls had it, else as the
// last arc left it, never more than the clamp; a move from a stop forgets the arc.
static void test_how_far_off_centre_the_next_arc_takes_the_robot_to_be()
{
    const struct {
        bool bothWalls;
        float yMm;     // + left of centre
        bool fromStop; // a new move from a stop after the arc
        float exitSideMm;
        float expect; // + right of centre
        const char *what;
    } rows[] = {
        {true, -20.0f, false, 0.0f, 20.0f, "both walls, right of centre"},
        {true, 20.0f, false, 10.0f, -20.0f, "the walls outrank the arc"},
        {false, -20.0f, false, 10.0f, 10.0f, "one wall: the last arc"},
        {false, -20.0f, true, 10.0f, 0.0f, "one wall, from a stop: nothing"},
        {false, 0.0f, false, 90.0f, 40.0f, "clamped"},
    };
    for (const auto &row : rows) {
        Rig r;
        r.p.wall.kp = 0.0f; // hold the robot where it is put
        r.p.wall.ki = 0.0f;
        r.p.sideSettleMm = 60.0f;
        r.p.sideMaxMm = 40.0f;
        r.world.rightWall = row.bothWalls;
        r.sim.yMm = row.yMm;
        r.begin();
        for (int i = 0; i < 100; ++i) {
            r.tick();
        }
        r.sc.exitSideMm = row.exitSideMm;
        if (row.fromStop) {
            r.begin();
        }
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(3.0f, row.expect, stepCellSideMm(r.sc, r.p), row.what);
    }
}

// The straight after an arc ends that much sooner or later, and for a tile drops a heading
// integral the arc left once the heading crosses over.
static void test_the_straight_after_an_arc()
{
    for (const float aheadMm : {0.0f, 12.0f, -12.0f}) {
        Rig r;
        r.p.arc = ArcParams{true, 300.0f, 100.0f, 8};
        stepCellBeginAfterArc(r.sc, r.p, r.sim.feedback(), 500.0f, 500.0f, 300.0f, 0.0f, 100.0f,
                              false, aheadMm);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 650.0f - aheadMm, r.sc.straight.targetMm); // 250 - 100
        MotionFeedback fb;
        for (const auto &at : {500.0f, 749.0f, 751.0f}) { // a tile of 250 past the arc's end
            fb.distMm = at;
            MotionTarget t;
            stepCellStep(r.sc, r.p, fb, r.view(), DT_MS, t);
            TEST_ASSERT_EQUAL(at < 750.0f, t.unwindTurn);
        }
    }
    Rig r;
    r.begin();
    MotionTarget t;
    stepCellStep(r.sc, r.p, r.sim.feedback(), r.view(), DT_MS, t);
    TEST_ASSERT_FALSE(t.unwindTurn);
}

// From rest to an arc in the next tile, within the cap, at the arc's speed or the leg's own, if
// lower; past the cap, or with no cap, at the cruise speed.
static void test_a_short_leg_from_rest_keeps_to_the_arc_speed()
{
    const struct {
        float capMm;
        float legSpeedMmS; // 0 = the arc's
        float want;
    } rows[] = {{600.0f, 0.0f, 450.0f},
                {600.0f, 380.0f, 380.0f},
                {0.0f, 380.0f, 650.0f},
                {100.0f, 0.0f, 650.0f}};
    for (const auto &row : rows) {
        Rig r;
        r.p.cruiseMmS = 650.0f;
        r.p.arc = ArcParams{true, 450.0f, 0.0f, 8};
        r.p.arc.restLegCapMm = row.capMm;
        r.p.arc.restLegSpeedMmS = row.legSpeedMmS;
        stepCellBeginToArc(r.sc, r.p, r.sim.feedback(), 0.0f); // the arc in the next tile
        TEST_ASSERT_EQUAL_FLOAT(row.want, r.sc.straight.vMaxMmS);
    }
    // A corner found on the way, the robot already up to speed, does not slow it to the cap.
    Rig r;
    r.p.cruiseMmS = 650.0f;
    r.p.arc = ArcParams{true, 450.0f, 0.0f, 8};
    r.p.arc.restLegCapMm = 600.0f;
    r.p.arc.restLegSpeedMmS = 380.0f;
    stepCellBegin(r.sc, r.p, r.sim.feedback(), 0.0f);
    stepCellContinueToArc(r.sc, r.p);
    TEST_ASSERT_EQUAL_FLOAT(650.0f, r.sc.straight.vMaxMmS);
}

// Through three tiles of 270 mm the boundaries move each centre and teach the tile size, and the
// cells are still counted three.
static void test_boundaries_along_a_run_teach_the_tile_size()
{
    Rig r;
    exactEdges(r);
    r.p.pitchMm = 250.0f;
    r.p.pitchMinMm = 235.0f;
    r.p.pitchMaxMm = 285.0f;
    r.p.pitchGain = 0.25f;
    r.world.leftEndX = 135.0f;   // the first boundary
    r.world.leftAgainX = 405.0f; // the second
    r.begin();
    MoveStatus st = MoveStatus::Running;
    int continued = 0;
    for (int i = 0; i < 3000 && st == MoveStatus::Running; ++i) {
        st = r.tick();
        if (r.sc.wallsReady && continued < 2) {
            stepCellContinue(r.sc, r.p);
            ++continued;
        }
    }
    TEST_ASSERT_EQUAL(asInt(MoveStatus::Done), asInt(st));
    TEST_ASSERT_EQUAL(2, r.sc.boundaries);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 250.0f + 0.25f * 20.0f, r.sc.pitchEstMm);
    // The third centre: the second boundary, then one learned tile and a half.
    const float pitch = r.sc.pitchEstMm;
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 405.0f + pitch + 0.5f * pitch, r.sim.distMm);
    TEST_ASSERT_EQUAL(3, stepCellCells(r.sc, r.p, r.sim.feedback()));
}

// An entry is placed where two new front readings put the wall; a doubtful pair places nothing.
static void test_a_wall_ahead_places_an_entry_only_by_two_readings_that_fit()
{
    ArcParams a;
    a.fixGateMm = 70.0f;
    a.fixAgreeMm = 15.0f;
    a.fixSquareDeg = 12.0f;
    const struct {
        float dist[2];
        uint16_t front[2];
        float headingDeg; // of the first reading
        float at;         // 0 = not placed
        const char *what;
    } rows[] = {
        {{900.0f, 930.0f}, {351, 317}, 0.0f, 1018.0f, "two that agree: their mean"},
        {{900.0f, 930.0f}, {351, 351}, 0.0f, 0.0f, "the same reading again is not a second"},
        {{900.0f, 930.0f}, {351, 290}, 0.0f, 0.0f, "they differ"},
        {{900.0f, 930.0f}, {351, 320}, 20.0f, 0.0f, "one taken off square"},
        {{900.0f, 930.0f}, {611, 577}, 0.0f, 0.0f, "another wall"},
    };
    for (const auto &r : rows) {
        FrontTrail t;
        MotionFeedback fb;
        WallView wv;
        wv.frontValid = true;
        for (int i = 0; i < 2; ++i) {
            fb.distMm = r.dist[i];
            fb.headingDeg = i == 0 ? r.headingDeg : 0.0f;
            wv.frontMm = r.front[i];
            frontTrailPush(t, fb, wv);
        }
        float at = 0.0f;
        TEST_ASSERT_EQUAL_MESSAGE(r.at > 0.0f, frontTrailPlace(t, a, 0.0f, 231.0f, 1000.0f, at),
                                  r.what);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.01f, r.at, at, r.what);
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_the_front_decides_where_the_move_stops);
    RUN_TEST(test_a_silent_front_blocks_unless_the_way_is_known_open);
    RUN_TEST(test_the_stop_target_does_not_follow_a_jittery_front_reading);
    RUN_TEST(test_one_stray_near_echo_does_not_move_the_stop);
    RUN_TEST(test_a_move_that_cannot_start_is_stuck);
    RUN_TEST(test_a_wall_the_verdict_missed_is_stopped_for_at_the_stop_point);
    RUN_TEST(test_walls_are_ready_before_the_centre);
    RUN_TEST(test_open_front_is_reported_open);
    RUN_TEST(test_continue_drives_through_and_samples_the_next_cell);
    RUN_TEST(test_silent_sensors_read_as_walls_and_unreliable);
    RUN_TEST(test_only_the_silent_sensor_is_not_heard);
    RUN_TEST(test_verdict_follows_the_majority);
    RUN_TEST(test_vote_counters_saturate);
    RUN_TEST(test_centres_on_whichever_side_walls_there_are);
    RUN_TEST(test_no_walls_holds_the_gyro_heading);
    RUN_TEST(test_the_wall_bias_survives_into_the_next_cell_but_not_a_turn);
    RUN_TEST(test_the_learned_bias_is_handed_back_as_a_heading_fix);
    RUN_TEST(test_cells_covered_come_from_the_odometer);
    RUN_TEST(test_a_blocked_move_can_resume_to_its_planned_centre);
    RUN_TEST(test_a_reverse_is_as_long_as_the_tiles_driven);
    RUN_TEST(test_a_reverse_centres_between_the_walls_in_view);
    RUN_TEST(test_a_long_reverse_learns_the_heading_error);
    RUN_TEST(test_a_side_wall_that_ends_moves_the_centre_onto_the_boundary);
    RUN_TEST(test_a_side_edge_moves_the_entry_of_an_arc);
    RUN_TEST(test_the_leg_between_two_arcs_is_the_late_start);
    RUN_TEST(test_how_far_off_centre_the_next_arc_takes_the_robot_to_be);
    RUN_TEST(test_the_straight_after_an_arc);
    RUN_TEST(test_a_wall_ahead_places_an_entry_only_by_two_readings_that_fit);
    RUN_TEST(test_a_short_leg_from_rest_keeps_to_the_arc_speed);
    RUN_TEST(test_boundaries_along_a_run_teach_the_tile_size);
    return UNITY_END();
}
