// ============================================================================
//  test_motion_primitives.cpp  --  Straight, Turn and Arc, closed loop against a small plant
//  (sim.h).
// ============================================================================

#include <initializer_list>
#include <unity.h>

#include "../../support/sim.h"

constexpr uint16_t DT_MS = 10;
constexpr float DT_S = 0.01f;

struct Rig {
    Sim sim;
    MotionControl mc;
    MotionControlParams cp = simControlParams();
    PlanParams plan = simPlanParams();

    // Step the loop once with the target a primitive produced.
    void drive(const MotionTarget &t)
    {
        sim.step(motionControlStep(mc, cp, t, sim.feedback(), DT_MS), DT_S);
    }

    // Drive a straight until it ends; `after` sees the robot after every tick.
    template <typename F> MoveStatus run(Straight &s, int maxTicks, F after, float trimDeg = 0.0f)
    {
        MoveStatus st = MoveStatus::Running;
        for (int i = 0; i < maxTicks && st == MoveStatus::Running; ++i) {
            MotionTarget t;
            st = straightStep(s, plan, sim.feedback(), trimDeg, DT_MS, t);
            drive(t);
            after(i);
        }
        return st;
    }
};

static void expectStatus(MoveStatus want, MoveStatus got, const char *why = "")
{
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(want), static_cast<int>(got), why);
}

static void test_a_straight_stops_on_its_target()
{
    static const struct {
        float distMm;
        uint16_t patienceMs;
    } rows[] = {{250.0f, 1000}, {1500.0f, 300}}; // a long healthy leg is never called stuck
    for (const auto &row : rows) {
        Rig r;
        r.plan.patienceMs = row.patienceMs;
        Straight s;
        straightBegin(s, r.sim.feedback(), row.distMm, 300.0f, 0.0f, 0.0f);
        expectStatus(MoveStatus::Done, r.run(s, 1500, [](int) {}));
        TEST_ASSERT_FLOAT_WITHIN(3.0f, row.distMm, r.sim.distMm);
    }
}

static void test_a_straight_steers_to_its_heading()
{
    static const struct {
        float startDeg, trimDeg, endDeg;
    } rows[] = {{8.0f, 0.0f, 0.0f},  // kicked off the line
                {0.0f, 5.0f, 5.0f}}; // trimmed by the walls
    for (const auto &row : rows) {
        Rig r;
        r.sim.headingDeg = row.startDeg;
        Straight s;
        straightBegin(s, r.sim.feedback(), 1000.0f, 200.0f, 0.0f, 0.0f);
        r.run(s, 100, [](int) {}, row.trimDeg);
        TEST_ASSERT_FLOAT_WITHIN(1.0f, row.endDeg, r.sim.headingDeg);
    }
}

// Both ways: a pass-through ends still rolling, and a cell added late is driven without stopping.
static void test_cells_chain_without_stopping()
{
    for (const float way : {1.0f, -1.0f}) {
        Rig r;
        Straight s;
        straightBegin(s, r.sim.feedback(), way * 250.0f, 300.0f, 300.0f, 0.0f);
        int ticks = 0;
        expectStatus(MoveStatus::Done, r.run(s, 400, [&](int i) { ticks = i + 1; }));
        TEST_ASSERT_TRUE(ticks > 20); // not "already there" on the first tick
        TEST_ASSERT_FLOAT_WITHIN(10.0f, way * 250.0f, r.sim.distMm);
        TEST_ASSERT_TRUE(way * r.sim.speedMmS > 200.0f);

        Rig c;
        straightBegin(s, c.sim.feedback(), way * 250.0f, 300.0f, 300.0f, 0.0f);
        float slowestMid = 1e9f;
        bool extended = false;
        expectStatus(MoveStatus::Done, c.run(s, 800, [&](int) {
            const float gone = way * c.sim.distMm;
            if (!extended && gone > 150.0f) {
                straightExtend(s, way * 250.0f, 0.0f); // decided late: one more cell, then stop
                extended = true;
            }
            if (gone > 200.0f && gone < 300.0f) {
                slowestMid = fminf(slowestMid, way * c.sim.speedMmS);
            }
        }));
        TEST_ASSERT_FLOAT_WITHIN(3.0f, way * 500.0f, c.sim.distMm);
        TEST_ASSERT_TRUE(slowestMid > 200.0f);
    }
}

static void test_forward_pass_through_begun_while_rolling_backward_is_not_done_at_once()
{
    Rig r;
    r.sim.vL = r.sim.vR = r.sim.speedMmS = -50.0f;
    Straight s;
    straightBegin(s, r.sim.feedback(), 250.0f, 300.0f, 300.0f, 0.0f);
    MotionTarget t;
    TEST_ASSERT_EQUAL(static_cast<int>(MoveStatus::Running),
                      static_cast<int>(straightStep(s, r.plan, r.sim.feedback(), 0.0f, DT_MS, t)));
}

static void test_retarget_moves_the_stop()
{
    Rig r;
    Straight s;
    straightBegin(s, r.sim.feedback(), 250.0f, 300.0f, 0.0f, 0.0f);
    bool done = false;
    for (int i = 0; i < 400 && !done; ++i) {
        if (i == 30) {
            straightRetarget(s, 220.0f, 0.0f,
                             r.plan.accelMmS2); // a wall said the centre is 30 mm nearer
        }
        MotionTarget t;
        done = straightStep(s, r.plan, r.sim.feedback(), 0.0f, DT_MS, t) == MoveStatus::Done;
        r.drive(t);
    }
    TEST_ASSERT_TRUE(done);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 220.0f, r.sim.distMm);
}

// A finish line pulled in nearer than the profile can stop is taken as the braking point: the robot
// brakes as hard as the plan allows and stops there, it does not run through and come back.
static void test_retarget_inside_the_braking_distance_does_not_reverse()
{
    Rig r;
    Straight s;
    straightBegin(s, r.sim.feedback(), 250.0f, 300.0f, 0.0f, 0.0f);
    float atRetarget = 0.0f;
    float backtrack = 0.0f;
    float last = 0.0f;
    bool done = false;
    for (int i = 0; i < 400 && !done; ++i) {
        if (i == 40) {
            atRetarget = s.refMm;
            straightRetarget(s, s.refMm - 60.0f, 0.0f, r.plan.accelMmS2); // 60 mm behind it
        }
        MotionTarget t;
        done = straightStep(s, r.plan, r.sim.feedback(), 0.0f, DT_MS, t) == MoveStatus::Done;
        r.drive(t);
        backtrack = r.sim.distMm < last - backtrack ? last - r.sim.distMm : backtrack;
        last = r.sim.distMm;
    }
    const float brakeMm = 300.0f * 300.0f / (2.0f * r.plan.accelMmS2);
    TEST_ASSERT_TRUE(done);
    TEST_ASSERT_TRUE(backtrack < 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, atRetarget + brakeMm, r.sim.distMm);
}

// Where a retarget puts the finish line. Braking from 150 mm/s at 500 mm/s^2 takes 22.5 mm.
static void test_a_retarget_never_asks_to_stop_shorter_than_it_can()
{
    static const struct {
        float speed, distMm, arrive;
        float lineMm;          // a finish line already moved (0 = as begun)
        float refMm, refSpeed; // the profile, if it is not where it began (0 = as begun)
        float newMm, wantMm;
        const char *why;
    } rows[] = {
        {150, 250, 0, 0, 0, 0, 100, 100, "beyond the braking distance: taken as given"},
        {150, 250, 0, 0, 0, 0, 10, 22.5f, "inside it: the braking point"},
        {-150, -250, 0, 0, 0, 0, 40, -22.5f, "the same in reverse"},
        {200, 250, 100, 0, 0, 0, 0, 30, "brakes only down to the arrival speed"},
        {150, 250, 0, 10, 0, 0, 8, 10, "a late line is not pushed out"},
        {150, 250, 0, 10, 0, 0, 60, 60, "but may be moved out"},
        {0, 250, 0, 54.8f, 55.5f, -20, -60, 54.8f, "a reference creeping back is not reversed"},
        {0, 100, 0, 0, 0, 0, -30, 0, "at rest: not behind the start"},
        {0, -100, 0, 0, 0, 0, 30, 0, "at rest, in reverse"},
    };
    for (const auto &row : rows) {
        Straight s;
        MotionFeedback fb;
        fb.speedMmS = row.speed;
        straightBegin(s, fb, row.distMm, fabsf(row.speed), row.arrive, 0.0f);
        if (row.lineMm != 0.0f) {
            s.targetMm = row.lineMm;
        }
        if (row.refMm != 0.0f) {
            s.refMm = row.refMm;
            s.refSpeedMmS = row.refSpeed;
        }
        straightRetarget(s, row.newMm, row.arrive, 500.0f);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(row.wantMm, s.targetMm, row.why);
    }
}

// What the odometer reads tick by tick while a straight asks for 100 mm.
static void test_stuck_means_no_progress_for_the_patience()
{
    static const struct {
        float (*distAt)(int);
        uint16_t patienceMs;
        MoveStatus want;
        const char *why;
    } rows[] = {
        {[](int) { return 0.0f; }, 500, MoveStatus::Stuck, "cannot move"},
        {[](int i) { return -1.0f * i; }, 500, MoveStatus::Stuck, "moving the wrong way"},
        {[](int i) { return (i & 1) ? 88.0f : 82.0f; }, 500, MoveStatus::Stuck, "hunting short"},
        // +-15 mm around the target: every swing crosses the tolerance band and never settles.
        {[](int i) { return 100.0f + 15.0f * sinf(0.314159f * i); }, 500, MoveStatus::Stuck,
         "limit cycle"},
        {[](int i) { return 0.03f * i; }, 1000, MoveStatus::Running, "a slow creep is progress"},
        {[](int) { return 0.0f; }, 0, MoveStatus::Running, "patience 0 never gives up"},
    };
    for (const auto &row : rows) {
        PlanParams plan = simPlanParams();
        plan.patienceMs = row.patienceMs;
        Straight s;
        MotionFeedback fb;
        straightBegin(s, fb, 100.0f, 100.0f, 0.0f, 0.0f);
        MoveStatus st = MoveStatus::Running;
        for (int i = 0; i < 600 && st == MoveStatus::Running; ++i) {
            fb.distMm = row.distAt(i);
            MotionTarget t;
            st = straightStep(s, plan, fb, 0.0f, DT_MS, t);
        }
        expectStatus(row.want, st, row.why);
    }
}

static void test_a_robot_shoved_back_near_the_target_recovers()
{
    Rig r; // patience 1000 ms: the 100 mm shove has to be made up inside it
    Straight s;
    straightBegin(s, r.sim.feedback(), 400.0f, 300.0f, 0.0f, 0.0f);
    bool shoved = false;
    MoveStatus st = MoveStatus::Running;
    for (int i = 0; i < 800 && st == MoveStatus::Running; ++i) {
        MotionTarget t;
        st = straightStep(s, r.plan, r.sim.feedback(), 0.0f, DT_MS, t);
        r.drive(t);
        if (!shoved && s.targetMm - r.sim.distMm < 20.0f) {
            r.sim.distMm -= 100.0f;
            shoved = true;
        }
    }
    TEST_ASSERT_TRUE(shoved);
    TEST_ASSERT_EQUAL(static_cast<int>(MoveStatus::Done), static_cast<int>(st));
}

static void test_extending_a_straight_restarts_the_stuck_count()
{
    PlanParams plan = simPlanParams();
    plan.patienceMs = 100; // 10 ticks
    Straight s;
    MotionFeedback fb; // the robot does not move
    straightBegin(s, fb, 250.0f, 150.0f, 150.0f, 0.0f);
    MotionTarget t;
    for (int i = 0; i < 8; ++i) {
        TEST_ASSERT_EQUAL(static_cast<int>(MoveStatus::Running),
                          static_cast<int>(straightStep(s, plan, fb, 0.0f, DT_MS, t)));
    }
    straightExtend(s, 250.0f, 0.0f); // 8 ticks idle so far: the count starts again
    for (int i = 0; i < 8; ++i) {
        TEST_ASSERT_EQUAL(static_cast<int>(MoveStatus::Running),
                          static_cast<int>(straightStep(s, plan, fb, 0.0f, DT_MS, t)));
    }
    MoveStatus st = MoveStatus::Running;
    for (int i = 0; i < 5 && st == MoveStatus::Running; ++i) {
        st = straightStep(s, plan, fb, 0.0f, DT_MS, t);
    }
    TEST_ASSERT_EQUAL(static_cast<int>(MoveStatus::Stuck), static_cast<int>(st));
}

static void test_a_straight_begins_at_the_measured_speed_or_a_given_reference()
{
    Rig r;
    r.sim.speedMmS = 150.0f;
    Straight s;
    straightBegin(s, r.sim.feedback(), 250.0f, 300.0f, 0.0f, 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(150.0f, s.refSpeedMmS);

    straightBeginFrom(s, 400.0f, 180.0f, 130.0f, 300.0f, 0.0f, 0.0f); // the move after an arc
    TEST_ASSERT_EQUAL_FLOAT(400.0f, s.refMm);
    TEST_ASSERT_EQUAL_FLOAT(180.0f, s.refSpeedMmS);
    TEST_ASSERT_EQUAL_FLOAT(530.0f, s.targetMm);
    MotionTarget t;
    straightStep(s, r.plan, r.sim.feedback(), 0.0f, DT_MS, t);
    TEST_ASSERT_FALSE(t.newMove);
}

// Run a turn to completion; returns the status it ended on.
static MoveStatus runTurn(Rig &r, float targetDeg, float deltaDeg, int maxTicks = 600)
{
    Turn t;
    turnBegin(t, r.sim.feedback(), targetDeg, deltaDeg);
    MoveStatus st = MoveStatus::Running;
    for (int i = 0; i < maxTicks && st == MoveStatus::Running; ++i) {
        MotionTarget tg;
        st = turnStep(t, r.plan, r.sim.feedback(), DT_MS, tg);
        r.drive(tg);
    }
    return st;
}

static void test_a_turn_ends_on_its_grid_heading_on_the_spot()
{
    static const struct {
        float startDeg, targetDeg, deltaDeg;
        int maxTicks;
        const char *why;
    } rows[] = {{0, 90, 90, 600, "left"},
                {0, -90, -90, 600, "right"},
                {170, -100, 90, 600, "across the wrap point"},
                {6, 90, 90, 600, "drifted before the turn: aim at the grid, not 96"},
                {0, 0, 0, 20, "nothing to turn: done at once"}};
    for (const auto &row : rows) {
        Rig r;
        r.sim.headingDeg = row.startDeg;
        expectStatus(MoveStatus::Done, runTurn(r, row.targetDeg, row.deltaDeg, row.maxTicks),
                     row.why);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(2.5f, row.targetDeg, r.sim.headingDeg, row.why);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(3.0f, 0.0f, r.sim.distMm, row.why);
    }
}

static void test_turn_180_goes_the_way_it_was_told()
{
    Rig r;
    // Told to go CCW: it must pass +90 on the way, not -90.
    Turn t;
    turnBegin(t, r.sim.feedback(), 180.0f, 180.0f);
    bool sawPositive = false;
    MoveStatus st = MoveStatus::Running;
    for (int i = 0; i < 800 && st == MoveStatus::Running; ++i) {
        MotionTarget tg;
        st = turnStep(t, r.plan, r.sim.feedback(), DT_MS, tg);
        r.drive(tg);
        sawPositive = sawPositive || (r.sim.headingDeg > 80.0f && r.sim.headingDeg < 100.0f);
    }
    TEST_ASSERT_EQUAL(static_cast<int>(MoveStatus::Done), static_cast<int>(st));
    TEST_ASSERT_TRUE(sawPositive);
    TEST_ASSERT_TRUE(r.sim.headingDeg > 177.0f || r.sim.headingDeg < -177.0f);
}

// Wheels that stick (the right one more, and slow to answer): a pivot's integral breaks them loose
// and must not carry on past the target, or the turn hunts around it.
static void test_a_turn_on_sticking_wheels_settles_instead_of_hunting()
{
    for (float target : {90.0f, -90.0f, 45.0f, 20.0f}) {
        Rig r;
        r.sim.breakawayDuty = 160.0f;
        r.sim.sustainDuty = 55.0f;
        r.sim.rightStick = 1.5f;
        r.sim.lag = 0.25f;
        r.cp.kiTurn = 20.0f;
        r.plan.patienceMs = 3000;
        Turn t;
        turnBegin(t, r.sim.feedback(), target, target);
        MoveStatus st = MoveStatus::Running;
        for (int i = 0; i < 1500 && st == MoveStatus::Running; ++i) {
            MotionTarget tg;
            st = turnStep(t, r.plan, r.sim.feedback(), DT_MS, tg);
            r.drive(tg);
        }
        TEST_ASSERT_EQUAL(static_cast<int>(MoveStatus::Done), static_cast<int>(st));
        TEST_ASSERT_FLOAT_WITHIN(2.5f, target, r.sim.headingDeg);
    }
}

static void test_turn_that_cannot_move_is_stuck()
{
    Rig r;
    r.plan.patienceMs = 100;
    r.plan.turnAccelDps2 = 0.0f;
    TEST_ASSERT_EQUAL(static_cast<int>(MoveStatus::Stuck),
                      static_cast<int>(runTurn(r, 90.0f, 90.0f, 50)));
}

static void test_turn_waits_out_the_settle_time()
{
    Rig r;
    r.plan.turnSettleMs = 200;
    Turn t;
    turnBegin(t, r.sim.feedback(), 0.0f, 0.0f);
    MotionTarget tg;
    // Already on target, but not for long enough yet.
    TEST_ASSERT_EQUAL(static_cast<int>(MoveStatus::Running),
                      static_cast<int>(turnStep(t, r.plan, r.sim.feedback(), DT_MS, tg)));
}

static void test_only_a_turn_asks_for_the_pivot_integral()
{
    const PlanParams plan = simPlanParams();
    MotionFeedback fb;
    MotionTarget t;
    Straight s;
    straightBegin(s, fb, 250.0f, 150.0f, 0.0f, 0.0f);
    straightStep(s, plan, fb, 0.0f, 10, t);
    TEST_ASSERT_FALSE(t.pivot);
    Turn turn;
    turnBegin(turn, fb, 90.0f, 90.0f);
    turnStep(turn, plan, fb, 10, t);
    TEST_ASSERT_TRUE(t.pivot);
}

static void test_only_the_first_step_of_a_move_is_flagged_as_new()
{
    const PlanParams plan = simPlanParams();
    MotionFeedback fb;
    MotionTarget t;
    Straight s;
    straightBegin(s, fb, 250.0f, 150.0f, 150.0f, 0.0f);
    straightStep(s, plan, fb, 0.0f, 10, t);
    TEST_ASSERT_TRUE(t.newMove);
    straightStep(s, plan, fb, 0.0f, 10, t);
    TEST_ASSERT_FALSE(t.newMove);
    straightExtend(s, 250.0f, 0.0f); // a chain of cells keeps its momentum
    straightStep(s, plan, fb, 0.0f, 10, t);
    TEST_ASSERT_FALSE(t.newMove);
    straightRetarget(s, 400.0f, 0.0f, plan.accelMmS2);
    straightStep(s, plan, fb, 0.0f, 10, t);
    TEST_ASSERT_FALSE(t.newMove);
    straightBegin(s, fb, 100.0f, 150.0f, 0.0f, 0.0f);
    straightStep(s, plan, fb, 0.0f, 10, t);
    TEST_ASSERT_TRUE(t.newMove);

    Turn turn;
    turnBegin(turn, fb, 90.0f, 90.0f);
    turnStep(turn, plan, fb, 10, t);
    TEST_ASSERT_TRUE(t.newMove);
    turnStep(turn, plan, fb, 10, t);
    TEST_ASSERT_FALSE(t.newMove);
}

static void test_a_move_starts_without_the_previous_moves_integral()
{
    Rig r;
    r.cp.kiTurn = 60.0f;
    r.cp.kiHold = 8.0f;
    MotionFeedback fb;
    fb.headingDeg = -3.0f; // held 3 deg short, so the turn integral winds up
    Turn turn;
    turnBegin(turn, fb, 0.0f, 0.0f);
    MotionTarget t;
    for (int i = 0; i < 100; ++i) {
        turnStep(turn, r.plan, fb, DT_MS, t);
        motionControlStep(r.mc, r.cp, t, fb, DT_MS);
    }
    TEST_ASSERT_TRUE(r.mc.turnIntegral > 2.0f);

    fb.headingDeg = 0.0f; // the straight starts on its heading
    Straight s;
    straightBegin(s, fb, 250.0f, 150.0f, 0.0f, 0.0f);
    straightStep(s, r.plan, fb, 0.0f, DT_MS, t);
    motionControlStep(r.mc, r.cp, t, fb, DT_MS);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.mc.turnIntegral);
}

// Straight on to the entry, then the heading sweeps with the odometer, at speed / radius.
static void test_an_arc_follows_the_odometer()
{
    const float length = 100.0f * 90.0f / ARC_RAD_TO_DEG;
    for (const float sweep : {90.0f, -90.0f}) {
        Arc a;
        arcBegin(a, 1000.0f, 1012.0f, 200.0f, 200.0f, 100.0f, 30.0f, sweep);
        PlanParams plan = simPlanParams();
        MotionFeedback fb;
        MotionTarget t;
        fb.distMm = 990.0f; // short of the entry, the reference already past it
        fb.headingDeg = 30.0f;
        expectStatus(MoveStatus::Running, arcStep(a, plan, fb, DT_MS, t));
        TEST_ASSERT_EQUAL_FLOAT(30.0f, t.headingRefDeg);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, t.yawRateRefDps);
        fb.distMm = 1000.0f + 0.5f * length;
        fb.headingDeg = 30.0f + 0.5f * sweep;
        arcStep(a, plan, fb, DT_MS, t);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 30.0f + 0.5f * sweep, t.headingRefDeg);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, (sweep > 0.0f ? 2.0f : -2.0f) * ARC_RAD_TO_DEG,
                                 t.yawRateRefDps);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 200.0f, t.speedRefMmS);
        TEST_ASSERT_TRUE(t.rolling);
        TEST_ASSERT_FALSE(t.pivot);
        fb.distMm = 1000.0f + length;
        fb.headingDeg = 30.0f + sweep;
        expectStatus(MoveStatus::Done, arcStep(a, plan, fb, DT_MS, t));
    }
}

static void test_a_quarter_circle_turns_the_robot_a_right_angle()
{
    Rig r;
    r.sim.speedMmS = 200.0f;
    Arc a;
    arcBegin(a, 0.0f, 0.0f, 200.0f, 200.0f, 130.0f, 0.0f, 90.0f);
    MoveStatus st = MoveStatus::Running;
    for (int i = 0; i < 400 && st == MoveStatus::Running; ++i) {
        MotionTarget t;
        st = arcStep(a, r.plan, r.sim.feedback(), DT_MS, t);
        r.drive(t);
    }
    expectStatus(MoveStatus::Done, st);
    TEST_ASSERT_FLOAT_WITHIN(6.0f, 130.0f * 90.0f / ARC_RAD_TO_DEG, r.sim.distMm);
    TEST_ASSERT_FLOAT_WITHIN(6.0f, 90.0f, r.sim.headingDeg);
    TEST_ASSERT_FLOAT_WITHIN(40.0f, 200.0f, r.sim.speedMmS);
}

// Driven along its heading reference, an arc ends where the circle does, (R, R) for a left turn,
// whether or not its turn rate eases in. Eased, the yaw reference starts and ends near 0 instead
// of jumping to speed / radius, and is the heading reference's rate.
static void test_an_eased_arc_ends_where_the_circle_does()
{
    constexpr float R = 130.0f;
    constexpr float V = 300.0f;
    for (const float q : {0.0f, 0.25f, 0.4f}) {
        Arc a;
        arcBegin(a, 0.0f, 0.0f, V, V, R, 0.0f, 90.0f, q);
        PlanParams plan = simPlanParams();
        MotionFeedback fb;
        MotionTarget t;
        float x = 0.0f;
        float y = 0.0f;
        float prevRef = 0.0f;
        float firstYaw = -1.0f;
        float lastYaw = 0.0f;
        constexpr float ds = 0.5f;
        for (fb.distMm = ds; fb.distMm < a.targetMm; fb.distMm += ds) {
            fb.headingDeg = prevRef;
            arcStep(a, plan, fb, DT_MS, t);
            const float h = 0.5f * (prevRef + t.headingRefDeg) / ARC_RAD_TO_DEG;
            x += ds * cosf(h);
            y += ds * sinf(h);
            // deg per mm, times mm/s: the yaw reference is the heading reference's rate.
            TEST_ASSERT_FLOAT_WITHIN(3.0f, (t.headingRefDeg - prevRef) / ds * V, t.yawRateRefDps);
            prevRef = t.headingRefDeg;
            if (firstYaw < 0.0f) {
                firstYaw = t.yawRateRefDps;
            }
            lastYaw = t.yawRateRefDps;
        }
        TEST_ASSERT_FLOAT_WITHIN(1.5f, R, x);
        TEST_ASSERT_FLOAT_WITHIN(1.5f, R, y);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 90.0f, prevRef);
        const float circleYaw = V / R * ARC_RAD_TO_DEG;
        if (q > 0.0f) {
            TEST_ASSERT_TRUE(firstYaw < 0.05f * circleYaw);
            TEST_ASSERT_TRUE(lastYaw < 0.05f * circleYaw);
        } else {
            TEST_ASSERT_FLOAT_WITHIN(1.0f, circleYaw, firstYaw);
        }
    }
}

static void test_an_arc_that_does_not_go_round_is_stuck()
{
    for (const float mmPerTick : {0.0f, 0.8f}) { // stalled, or wheels turning against a wall
        Arc a;
        arcBegin(a, 0.0f, 0.0f, 200.0f, 200.0f, 100.0f, 0.0f, 90.0f);
        PlanParams plan = simPlanParams();
        MotionFeedback fb; // the heading stays at 0
        MoveStatus st = MoveStatus::Running;
        for (int i = 0; i < 2000 && st == MoveStatus::Running; ++i) {
            fb.distMm = mmPerTick * static_cast<float>(i);
            MotionTarget t;
            st = arcStep(a, plan, fb, DT_MS, t);
        }
        expectStatus(MoveStatus::Stuck, st);
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_straight_stops_on_its_target);
    RUN_TEST(test_a_straight_steers_to_its_heading);
    RUN_TEST(test_cells_chain_without_stopping);
    RUN_TEST(test_forward_pass_through_begun_while_rolling_backward_is_not_done_at_once);
    RUN_TEST(test_retarget_moves_the_stop);
    RUN_TEST(test_retarget_inside_the_braking_distance_does_not_reverse);
    RUN_TEST(test_a_retarget_never_asks_to_stop_shorter_than_it_can);
    RUN_TEST(test_stuck_means_no_progress_for_the_patience);
    RUN_TEST(test_a_robot_shoved_back_near_the_target_recovers);
    RUN_TEST(test_extending_a_straight_restarts_the_stuck_count);
    RUN_TEST(test_a_straight_begins_at_the_measured_speed_or_a_given_reference);
    RUN_TEST(test_a_turn_ends_on_its_grid_heading_on_the_spot);
    RUN_TEST(test_turn_180_goes_the_way_it_was_told);
    RUN_TEST(test_a_turn_on_sticking_wheels_settles_instead_of_hunting);
    RUN_TEST(test_turn_that_cannot_move_is_stuck);
    RUN_TEST(test_turn_waits_out_the_settle_time);
    RUN_TEST(test_only_a_turn_asks_for_the_pivot_integral);
    RUN_TEST(test_only_the_first_step_of_a_move_is_flagged_as_new);
    RUN_TEST(test_a_move_starts_without_the_previous_moves_integral);
    RUN_TEST(test_an_arc_follows_the_odometer);
    RUN_TEST(test_a_quarter_circle_turns_the_robot_a_right_angle);
    RUN_TEST(test_an_eased_arc_ends_where_the_circle_does);
    RUN_TEST(test_an_arc_that_does_not_go_round_is_stuck);
    return UNITY_END();
}
