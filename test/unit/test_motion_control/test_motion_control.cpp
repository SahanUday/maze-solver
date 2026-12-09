// ============================================================================
//  test_motion_control.cpp  --  motionControlStep() tests. No hardware needed.
// ============================================================================

#include <unity.h>

#include "motion/MotionControl.h"

static MotionControlParams params()
{
    MotionControlParams p;
    p.pwmTop = 799;
    return p;
}

// One tick from rest: only the gains and the inputs a row names are not zero.
static void test_each_term_turns_into_duty()
{
    static const struct {
        void (*set)(MotionControlParams &, MotionTarget &, MotionFeedback &);
        int16_t left, right;
        const char *why;
    } rows[] = {
        {[](MotionControlParams &, MotionTarget &t, MotionFeedback &) {
             t.distRefMm = 100.0f;
             t.speedRefMmS = 200.0f;
         },
         0, 0, "all gains zero"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p.ffPwmPerMmS = 1.0f;
             t.speedRefMmS = 300.0f;
         },
         300, 300, "speed feedforward"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p.kpDist = 2.0f;
             t.distRefMm = 50.0f;
         },
         100, 100, "distance error"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &fb) {
             p.kdDist = 0.5f;
             t.speedRefMmS = 200.0f;
             fb.speedMmS = 100.0f;
         },
         50, 50, "speed error"},
        // Heading is CCW positive: wanting +10 deg is a left turn, the right wheel faster.
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p.kpTurn = 5.0f;
             t.headingRefDeg = 10.0f;
         },
         -50, 50, "heading error"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &fb) {
             p.kpTurn = 1.0f;
             t.headingRefDeg = -170.0f;
             fb.headingDeg = 170.0f;
         },
         -20, 20, "the short way across the wrap"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &fb) {
             p.ffPwmPerDps = 2.0f;
             p.kdTurn = 1.0f;
             t.yawRateRefDps = 100.0f;
             fb.yawRateDps = 40.0f;
         },
         -260, 260, "yaw rate: 2*100 + 1*(100-40)"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p.ffPwmPerDps = 1.0f;
             p.ffPwmPerDpsRolling = 2.0f;
             t.yawRateRefDps = 50.0f;
         },
         -50, 50, "a pivot keeps its own yaw feedforward"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p.ffPwmPerDps = 1.0f;
             p.ffPwmPerDpsRolling = 2.0f;
             t.yawRateRefDps = 50.0f;
             t.rolling = true;
         },
         -100, 100, "an arc takes the rolling one"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p.ffPwmPerDps = 1.0f;
             t.yawRateRefDps = 50.0f;
             t.rolling = true;
         },
         -50, 50, "no rolling one set"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p.ffPwmPerMmS = 1.0f;
             p.ffScaleR = 1.2f;
             t.speedRefMmS = 200.0f;
         },
         200, 240, "the right scale"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p.ffPwmFriction = 60.0f;
             p.ffScaleR = 1.2f;
             t.speedRefMmS = 50.0f;
         },
         60, 72, "friction, scaled on the right"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p.ffPwmFriction = 60.0f;
             p.ffScaleR = 1.2f;
             t.speedRefMmS = -50.0f;
         },
         -60, -72, "friction in reverse"},
        {[](MotionControlParams &p, MotionTarget &, MotionFeedback &) { p.ffPwmFriction = 60.0f; },
         0, 0, "no friction term at a standstill reference"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p.kpDist = 100.0f;
             t.distRefMm = 1000.0f;
         },
         799, 799, "clamped to the top"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p.kpDist = 1.0f;
             p.minPwmL = p.minPwmR = 100;
             t.distRefMm = -5000.0f;
         },
         -799, -799, "the deadband keeps sign and top"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p.kpDist = 0.01f;
             p.minPwmL = p.minPwmR = 100;
             t.distRefMm = 10.0f;
         },
         0, 0, "a tiny command is no start pulse"},
        {[](MotionControlParams &p, MotionTarget &t, MotionFeedback &) {
             p = MotionControlParams{}; // never configured
             p.kpDist = 5.0f;
             t.distRefMm = 100.0f;
         },
         0, 0, "no PWM top, no output"},
    };
    for (const auto &row : rows) {
        MotionControl mc;
        MotionControlParams p = params();
        MotionTarget t;
        MotionFeedback fb;
        row.set(p, t, fb);
        const MotionOutput o = motionControlStep(mc, p, t, fb, 10);
        TEST_ASSERT_EQUAL_INT16_MESSAGE(row.left, o.left, row.why);
        TEST_ASSERT_EQUAL_INT16_MESSAGE(row.right, o.right, row.why);
    }
}

static void test_integral_accumulates_and_is_clamped()
{
    MotionControl mc;
    MotionControlParams p = params();
    p.kiDist = 1.0f;
    MotionTarget t;
    t.distRefMm = 100.0f;
    MotionOutput o;
    for (int i = 0; i < 1000; ++i) {
        o = motionControlStep(mc, p, t, MotionFeedback{}, 10);
    }
    TEST_ASSERT_EQUAL_INT16(static_cast<int16_t>(MOTION_INTEGRAL_MAX_DUTY), o.left);
}

static void test_integral_is_off_when_its_gain_is_zero()
{
    MotionControl mc;
    MotionControlParams p = params();
    MotionTarget t;
    t.distRefMm = 100.0f;
    motionControlStep(mc, p, t, MotionFeedback{}, 10);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mc.distIntegral);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mc.turnIntegral);
}

static void test_turn_integral_acts_on_heading_error()
{
    MotionControl mc;
    MotionControlParams p = params();
    p.kiTurn = 10.0f;
    MotionTarget t;
    t.headingRefDeg = 10.0f;
    MotionOutput o;
    for (int i = 0; i < 10; ++i) {
        o = motionControlStep(mc, p, t, MotionFeedback{}, 10);
    }
    TEST_ASSERT_TRUE(o.right > 0);
    TEST_ASSERT_TRUE(o.left < 0);
}

static void test_deadband_lifts_small_commands_past_the_start_threshold()
{
    MotionControl mc;
    MotionControlParams p = params();
    p.kpDist = 1.0f;
    p.minPwmL = 100;
    p.minPwmR = 200;
    MotionTarget t;
    t.distRefMm = 10.0f;
    const MotionOutput o = motionControlStep(mc, p, t, MotionFeedback{}, 10);
    TEST_ASSERT_TRUE(o.left >= 100 && o.left < 120);
    TEST_ASSERT_TRUE(o.right >= 200 && o.right < 220);
}

// The heading integral has its own gain while driving: the turn-sized one rings on a straight.
static float heldAngular(const MotionControlParams &p, bool pivot)
{
    MotionControl mc;
    MotionTarget t;
    t.headingRefDeg = 10.0f; // 10 deg to turn left, nothing else asked
    t.pivot = pivot;
    MotionOutput o;
    for (int i = 0; i < 100; ++i) { // one second
        o = motionControlStep(mc, p, t, MotionFeedback{}, 10);
    }
    return static_cast<float>(o.right - o.left) * 0.5f;
}

static void test_a_straight_uses_the_hold_integral_and_a_pivot_the_turn_one()
{
    MotionControlParams p = params();
    p.kiTurn = 20.0f;
    // kiHold at its default, -1, falls back to the turn gain: 20 * 10 deg * 1 s = 200.
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 200.0f, heldAngular(p, false));
    p.kiHold = 2.0f;
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 20.0f, heldAngular(p, false));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 200.0f, heldAngular(p, true));
}

// The integral breaks the wheels loose; once the error has flipped it points the wrong way.
static void test_a_pivot_drops_an_integral_that_points_against_the_error()
{
    MotionControl mc;
    MotionControlParams p = params();
    p.kiTurn = 20.0f;
    MotionTarget t;
    t.pivot = true;
    t.headingRefDeg = 10.0f;
    for (int i = 0; i < 50; ++i) {
        motionControlStep(mc, p, t, MotionFeedback{}, 10); // wound up against +10 deg
    }
    TEST_ASSERT_TRUE(mc.turnIntegral > 0.0f);
    MotionFeedback fb;
    fb.headingDeg = 12.0f; // overshot: the error is now -2 deg
    motionControlStep(mc, p, t, fb, 10);
    TEST_ASSERT_TRUE(mc.turnIntegral <= 0.0f);
}

static void test_a_straight_keeps_its_heading_integral_through_an_overshoot()
{
    MotionControl mc;
    MotionControlParams p = params();
    p.kiHold = 2.0f;
    MotionTarget t;
    t.headingRefDeg = 10.0f;
    for (int i = 0; i < 50; ++i) {
        motionControlStep(mc, p, t, MotionFeedback{}, 10);
    }
    const float wound = mc.turnIntegral;
    MotionFeedback fb;
    fb.headingDeg = 10.5f;
    motionControlStep(mc, p, t, fb, 10);
    TEST_ASSERT_TRUE(mc.turnIntegral > 0.9f * wound); // it holds a steady disturbance
}

static void test_a_new_move_starts_from_zero_integrals()
{
    MotionControlParams p = params();
    p.kiDist = 2.0f;
    p.kiTurn = 20.0f;
    p.kiHold = 2.0f;
    MotionControl mc;
    mc.distIntegral = 10.0f; // wound up by the last move
    mc.turnIntegral = 1.0f;
    MotionTarget t;
    t.newMove = true;
    const MotionOutput o = motionControlStep(mc, p, t, MotionFeedback{}, 10);
    TEST_ASSERT_EQUAL_INT16(0, o.left);
    TEST_ASSERT_EQUAL_INT16(0, o.right);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mc.distIntegral);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mc.turnIntegral);
}

static void test_a_move_in_progress_keeps_its_integrals()
{
    MotionControlParams p = params();
    p.kiDist = 2.0f;
    MotionControl mc;
    mc.distIntegral = 10.0f;
    const MotionOutput o = motionControlStep(mc, p, MotionTarget{}, MotionFeedback{}, 10);
    TEST_ASSERT_EQUAL_INT16(20, o.left); // kiDist * integral
    TEST_ASSERT_EQUAL_FLOAT(10.0f, mc.distIntegral);
}

static MotionControlParams stallParams()
{
    MotionControlParams p = params();
    p.kpDist = 10.0f;
    p.stallDuty = 100;
    p.stallTimeMs = 50;
    p.stallMinSpeedMmS = 5.0f;
    p.stallMinYawDps = 5.0f;
    return p;
}

static void test_stall_cuts_the_output_and_latches()
{
    MotionControl mc;
    const MotionControlParams p = stallParams();
    MotionTarget t;
    t.distRefMm = 100.0f;
    MotionOutput o;
    for (int i = 0; i < 10; ++i) {
        o = motionControlStep(mc, p, t, MotionFeedback{}, 10);
    }
    TEST_ASSERT_TRUE(mc.stalled);
    TEST_ASSERT_EQUAL_INT16(0, o.left);
    // Stays latched even when the target is reached.
    t.distRefMm = 0.0f;
    o = motionControlStep(mc, p, t, MotionFeedback{}, 10);
    TEST_ASSERT_TRUE(mc.stalled);
    TEST_ASSERT_EQUAL_INT16(0, o.right);
}

static void test_a_brief_stop_resets_the_stall_timer()
{
    MotionControl mc;
    const MotionControlParams p = stallParams();
    MotionTarget t;
    t.distRefMm = 100.0f;
    MotionFeedback moving;
    moving.speedMmS = 50.0f;
    for (int round = 0; round < 10; ++round) {
        for (int i = 0; i < 3; ++i) {
            motionControlStep(mc, p, t, MotionFeedback{}, 10); // 30 ms still: under the limit
        }
        motionControlStep(mc, p, t, moving, 10);
    }
    TEST_ASSERT_FALSE(mc.stalled);
}

static void test_only_a_robot_that_neither_moves_nor_rotates_is_stalled()
{
    static const struct {
        float speedMmS, yawDps;
        bool protection, stalled;
        const char *why;
    } rows[] = {{0, 0, true, true, "still"},
                {50, 0, true, false, "driving"},
                {0, 90, true, false, "pivoting"},
                {0, 0, false, false, "protection is off by default"}};
    for (const auto &row : rows) {
        MotionControl mc;
        MotionControlParams p = stallParams();
        if (!row.protection) {
            p = params();
            p.kpDist = 10.0f;
        }
        MotionTarget t;
        t.distRefMm = 100.0f;
        MotionFeedback fb;
        fb.speedMmS = row.speedMmS;
        fb.yawRateDps = row.yawDps;
        for (int i = 0; i < 1000; ++i) {
            motionControlStep(mc, p, t, fb, 10);
        }
        TEST_ASSERT_EQUAL_MESSAGE(row.stalled, mc.stalled, row.why);
    }
}

static void test_only_a_reset_clears_a_latched_stall()
{
    MotionControl mc;
    mc.stalled = true;
    mc.distIntegral = 12.0f;
    mc.turnIntegral = -30.0f;
    motionControlClearIntegrals(mc);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mc.distIntegral);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mc.turnIntegral);
    TEST_ASSERT_TRUE(mc.stalled);
    MotionTarget t;
    t.newMove = true;
    motionControlStep(mc, params(), t, MotionFeedback{}, 10);
    TEST_ASSERT_TRUE(mc.stalled);
    mc.distIntegral = 5.0f;
    motionControlReset(mc);
    TEST_ASSERT_FALSE(mc.stalled);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mc.distIntegral);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_each_term_turns_into_duty);
    RUN_TEST(test_integral_accumulates_and_is_clamped);
    RUN_TEST(test_integral_is_off_when_its_gain_is_zero);
    RUN_TEST(test_turn_integral_acts_on_heading_error);
    RUN_TEST(test_deadband_lifts_small_commands_past_the_start_threshold);
    RUN_TEST(test_a_straight_uses_the_hold_integral_and_a_pivot_the_turn_one);
    RUN_TEST(test_a_pivot_drops_an_integral_that_points_against_the_error);
    RUN_TEST(test_a_straight_keeps_its_heading_integral_through_an_overshoot);
    RUN_TEST(test_a_new_move_starts_from_zero_integrals);
    RUN_TEST(test_a_move_in_progress_keeps_its_integrals);
    RUN_TEST(test_stall_cuts_the_output_and_latches);
    RUN_TEST(test_a_brief_stop_resets_the_stall_timer);
    RUN_TEST(test_only_a_robot_that_neither_moves_nor_rotates_is_stalled);
    RUN_TEST(test_only_a_reset_clears_a_latched_stall);
    return UNITY_END();
}
