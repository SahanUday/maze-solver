// ============================================================================
//  test_line_follow.cpp  --  the line follower: steering, searching, the ramp, the end on white
//  floor and the end onto Section B's black floor (ADR 0037). No hardware.
// ============================================================================

#include <unity.h>

#include "motion/LineFollow.h"

static LineParams params()
{
    LineParams p;
    p.kp = 0.3f;
    p.kd = 0.0f;
    p.steerMaxDeg = 15.0f;
    p.speedMmS = 130.0f;
    p.accelMmS2 = 400.0f;
    p.searchRateDps = 60.0f;
    p.searchSpeedMmS = 0.0f;
    p.lostTimeoutMs = 3000;
    return p;
}

static LineView onLine(float errMm)
{
    LineView v;
    v.valid = true;
    v.onLine = true;
    v.errMm = errMm;
    return v;
}

static LineView allWhite()
{
    LineView v;
    v.valid = true;
    v.allWhite = true;
    return v;
}

static LineView allBlack()
{
    LineView v;
    v.valid = true;
    v.allBlack = true;
    return v;
}

constexpr uint16_t DT = 10;

// A tick with the floor class read from the view alone (no air).
static LineStatus lineFollowStep(LineFollow &lf, const LineParams &p, const MotionFeedback &fb,
                                 const LineView &lv, int16_t incline, uint16_t dtMs,
                                 MotionTarget &out)
{
    const uint16_t raw[IR_CHANNEL_COUNT] = {};
    return lineFollowStep(lf, p, fb, lv, classifyFloor(lv, raw, 0, 0), incline, dtMs, out);
}

static void test_a_line_to_the_left_steers_left_by_kp_times_the_error()
{
    LineFollow lf;
    MotionFeedback fb;
    fb.headingDeg = 10.0f;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    const LineStatus st = lineFollowStep(lf, params(), fb, onLine(10.0f), 0, DT, t);
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Following), static_cast<int>(st));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f + 0.3f * 10.0f, t.headingRefDeg); // CCW = left
    TEST_ASSERT_TRUE(t.newMove);
    lineFollowStep(lf, params(), fb, onLine(10.0f), 0, DT, t);
    TEST_ASSERT_FALSE(t.newMove);
}

static void test_the_steering_offset_is_clamped()
{
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    LineParams p = params();
    p.kp = 5.0f;
    lineFollowStep(lf, p, fb, onLine(-30.0f), 0, DT, t);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -15.0f, t.headingRefDeg);
}

static void test_the_speed_ramps_to_the_line_speed_and_is_a_reference_not_a_distance()
{
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    for (int i = 0; i < 200; ++i) {
        lineFollowStep(lf, params(), fb, onLine(0.0f), 0, DT, t);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 130.0f, t.speedRefMmS);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, fb.distMm, t.distRefMm);
    TEST_ASSERT_FALSE(t.pivot);
}

static void test_a_lost_line_is_searched_for_toward_the_side_it_was_last_seen()
{
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    lineFollowStep(lf, params(), fb, onLine(-12.0f), 0, DT, t); // last seen on the right
    const LineStatus st = lineFollowStep(lf, params(), fb, allWhite(), 0, DT, t);
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Searching), static_cast<int>(st));
    TEST_ASSERT_TRUE(t.yawRateRefDps < 0.0f); // clockwise
    TEST_ASSERT_TRUE(t.headingRefDeg < fb.headingDeg);
}

static void test_the_search_gives_up_after_the_timeout()
{
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    LineStatus st = LineStatus::Following;
    int ticks = 0;
    while (st != LineStatus::Lost && ticks < 1000) {
        st = lineFollowStep(lf, params(), fb, allWhite(), 0, DT, t);
        ++ticks;
    }
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Lost), static_cast<int>(st));
    TEST_ASSERT_INT_WITHIN(2, 300, ticks); // 3000 ms at 10 ms
}

static void test_finding_the_line_again_ends_the_search()
{
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    for (int i = 0; i < 50; ++i) {
        lineFollowStep(lf, params(), fb, allWhite(), 0, DT, t);
    }
    const LineStatus st = lineFollowStep(lf, params(), fb, onLine(3.0f), 0, DT, t);
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Following), static_cast<int>(st));
}

static void test_all_black_is_not_a_lost_line()
{
    LineFollow lf;
    MotionFeedback fb;
    fb.headingDeg = 20.0f;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    lineFollowStep(lf, params(), fb, onLine(0.0f), 0, DT, t);
    LineStatus st = LineStatus::Searching;
    for (int i = 0; i < 400; ++i) {
        st = lineFollowStep(lf, params(), fb, allBlack(), 0, DT, t);
    }
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Following), static_cast<int>(st));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 20.0f, t.headingRefDeg); // along the last good heading
}

static void test_all_white_on_the_ramp_is_ignored()
{
    LineParams p = params();
    p.rampInclineCounts = 1800;
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    LineStatus st = LineStatus::Searching;
    for (int i = 0; i < 400; ++i) {
        st = lineFollowStep(lf, p, fb, allWhite(), 3000, DT, t); // a lifted array on the slope
    }
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Following), static_cast<int>(st));
    st = lineFollowStep(lf, p, fb, allWhite(), 0, DT, t); // flat again: now it is lost ground
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Searching), static_cast<int>(st));
}

static void test_a_line_gone_for_the_end_distance_ends_the_run()
{
    LineParams p = params();
    p.endLostMm = 100.0f;
    p.searchSpeedMmS = 60.0f;
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    lineFollowStep(lf, p, fb, onLine(0.0f), 0, DT, t);
    LineStatus st = LineStatus::Following;
    for (int i = 0; i < 2000 && st != LineStatus::Ended; ++i) {
        fb.distMm += t.speedRefMmS * 0.01f;
        fb.speedMmS = t.speedRefMmS;
        st = lineFollowStep(lf, p, fb, allWhite(), 0, DT, t);
    }
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Ended), static_cast<int>(st));
}

static void test_the_end_rule_is_off_when_the_line_was_never_seen()
{
    LineParams p = params();
    p.endLostMm = 50.0f;
    p.searchSpeedMmS = 60.0f;
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, false);
    MotionTarget t;
    LineStatus st = LineStatus::Following;
    for (int i = 0; i < 200; ++i) {
        fb.distMm += 1.0f;
        st = lineFollowStep(lf, p, fb, allWhite(), 0, DT, t);
    }
    TEST_ASSERT_TRUE(st != LineStatus::Ended);
}

static void test_a_big_error_slows_the_robot_when_asked()
{
    LineParams p = params();
    p.slowdownErrMm = 20.0f;
    p.slowdownPct = 50;
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    for (int i = 0; i < 300; ++i) {
        lineFollowStep(lf, p, fb, onLine(20.0f), 0, DT, t);
    }
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 65.0f, t.speedRefMmS);
}

// ---- The end onto Section B's floor (ADR 0037) ------------------------------------------------

static LineParams floorParams()
{
    LineParams p = params();
    p.floorBlackMm = 12.0f;
    p.floorLongMm = 60.0f;
    p.floorGlitchMm = 4.0f;
    p.rampInclineCounts = 1800;
    return p;
}

// Drive `mm` at 1 mm a tick over one view and floor class; the last status.
static LineStatus over(LineFollow &lf, const LineParams &p, MotionFeedback &fb, const LineView &v,
                       FloorClass floor, float mm, int16_t incline = 0)
{
    MotionTarget t;
    LineStatus st = LineStatus::Following;
    for (float d = 0.0f; d < mm && st != LineStatus::OnFloor; d += 1.0f) {
        fb.distMm += 1.0f;
        st = lineFollowStep(lf, p, fb, v, floor, incline, DT, t);
    }
    return st;
}

static void test_black_floor_then_the_markers_frame_is_the_lines_end()
{
    const LineParams p = floorParams();
    LineFollow lf;
    MotionFeedback fb;
    fb.headingDeg = 30.0f;
    lineFollowBegin(lf, fb, true);
    over(lf, p, fb, onLine(0.0f), FloorClass::Mixed, 100.0f);
    const float boardEndMm = fb.distMm;
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Following),
                      static_cast<int>(over(lf, p, fb, allBlack(), FloorClass::Black, 35.0f)));
    const LineStatus st = over(lf, p, fb, allWhite(), FloorClass::White, 1.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::OnFloor), static_cast<int>(st));
    TEST_ASSERT_FLOAT_WITHIN(1.5f, boardEndMm, lf.floorFromMm);
    MotionTarget t;
    lineFollowStep(lf, p, fb, allWhite(), FloorClass::White, 0, DT, t);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 30.0f, t.headingRefDeg); // on along the line's last heading
    TEST_ASSERT_TRUE(t.speedRefMmS > 0.0f);                  // still rolling
}

static void test_black_running_on_without_a_frame_is_the_lines_end_too()
{
    const LineParams p = floorParams();
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    over(lf, p, fb, onLine(0.0f), FloorClass::Mixed, 50.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::OnFloor),
                      static_cast<int>(over(lf, p, fb, allBlack(), FloorClass::Black, 80.0f)));
}

// A dark patch on the board (a seam, a dip) that the line comes back after is not the end, and the
// white that follows later is a lost line again, searched for.
static void test_black_the_line_comes_back_after_is_not_the_end()
{
    const LineParams p = floorParams();
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    over(lf, p, fb, onLine(0.0f), FloorClass::Mixed, 50.0f);
    over(lf, p, fb, allBlack(), FloorClass::Black, 30.0f); // past floorBlackMm, short of long
    over(lf, p, fb, onLine(0.0f), FloorClass::Mixed, 20.0f);
    TEST_ASSERT_FALSE(lf.offBoard);
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Searching),
                      static_cast<int>(over(lf, p, fb, allWhite(), FloorClass::White, 1.0f)));
}

// Section B's floor read 1019-1023, "air", on the robot (2026-12-04): black, then air, then the
// frame is the line's end, as black alone is.
static void test_floor_that_reads_as_air_is_the_floor()
{
    const LineParams p = floorParams();
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    over(lf, p, fb, onLine(0.0f), FloorClass::Mixed, 50.0f);
    over(lf, p, fb, allBlack(), FloorClass::Black, 8.0f);
    over(lf, p, fb, allBlack(), FloorClass::Air, 30.0f);
    TEST_ASSERT_TRUE(lf.offBoard);
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::OnFloor),
                      static_cast<int>(over(lf, p, fb, allWhite(), FloorClass::White, 1.0f)));
}

// The ramp up into Section B ends on the entry tile: the robot is still nose-up there.
static void test_the_end_is_told_nose_up_at_the_top_of_the_ramp()
{
    const LineParams p = floorParams();
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    over(lf, p, fb, onLine(0.0f), FloorClass::Mixed, 50.0f, 3000);
    over(lf, p, fb, allBlack(), FloorClass::Black, 35.0f, 3000);
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::OnFloor),
                      static_cast<int>(over(lf, p, fb, allWhite(), FloorClass::White, 1.0f, 3000)));
}

static void test_with_no_floor_rule_black_is_never_the_end()
{
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    over(lf, params(), fb, onLine(0.0f), FloorClass::Mixed, 50.0f);
    TEST_ASSERT_EQUAL(
        static_cast<int>(LineStatus::Following),
        static_cast<int>(over(lf, params(), fb, allBlack(), FloorClass::Black, 300.0f)));
}

// The follower's reference position is the odometer (a speed with nothing to correct it) unless the
// speed is held: then it advances at the reference speed, so a robot that falls behind is pushed.
static void test_the_reference_position_is_the_odometer_unless_the_speed_is_held()
{
    LineFollow lf;
    MotionFeedback fb;
    fb.distMm = 500.0f;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    lineFollowStep(lf, params(), fb, onLine(0.0f), 0, DT, t);
    TEST_ASSERT_EQUAL_FLOAT(500.0f, t.distRefMm);

    LineParams held = params();
    held.holdSpeed = true;
    held.accelMmS2 = 1e6f; // the reference speed is the setting at once
    LineFollow lh;
    lineFollowBegin(lh, fb, true);
    lineFollowStep(lh, held, fb, onLine(0.0f), 0, DT, t);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 500.0f + 130.0f * 0.01f, t.distRefMm);
    // The robot standing still: the reference runs ahead and stops at the lag.
    for (int i = 0; i < 100; ++i) {
        lineFollowStep(lh, held, fb, onLine(0.0f), 0, DT, t);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 500.0f + held.holdLagMm, t.distRefMm);
}

// A robot that keeps up is pushed by its lag only: the reference stays one tick ahead.
static void test_a_held_speed_goes_on_at_the_reference_speed_while_the_robot_keeps_up()
{
    LineParams held = params();
    held.holdSpeed = true;
    held.accelMmS2 = 1e6f;
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    for (int i = 0; i < 200; ++i) {
        lineFollowStep(lf, held, fb, onLine(0.0f), 0, DT, t);
        fb.distMm += 130.0f * 0.01f; // exactly on the reference
    }
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1.3f, t.distRefMm - fb.distMm + 1.3f);
}

// Searching drops the held reference: it begins again from the robot when the line is back.
static void test_a_held_reference_starts_again_from_the_robot_after_a_search()
{
    LineParams held = params();
    held.holdSpeed = true;
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    for (int i = 0; i < 20; ++i) {
        lineFollowStep(lf, held, fb, onLine(0.0f), 0, DT, t);
    }
    fb.distMm = 400.0f;
    lineFollowStep(lf, held, fb, allWhite(), 0, DT, t); // lost: a search
    lineFollowStep(lf, held, fb, onLine(0.0f), 0, DT, t);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 400.0f, t.distRefMm);
}

// With a slowdown the speed falls with the line error to the share given at the error given, and
// the floor after the line is read at its own speed, not the line's.
static void test_a_bend_slows_the_line_and_the_floor_has_its_own_speed()
{
    LineParams p = params();
    p.accelMmS2 = 1e6f;
    p.speedMmS = 200.0f;
    p.slowdownErrMm = 20.0f;
    p.slowdownPct = 50;
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    lineFollowStep(lf, p, fb, onLine(0.0f), 0, DT, t);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 200.0f, t.speedRefMmS);
    lineFollowStep(lf, p, fb, onLine(20.0f), 0, DT, t);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 100.0f, t.speedRefMmS);

    p.floorBlackMm = 12.0f;
    p.floorLongMm = 60.0f;
    p.floorSpeedMmS = 130.0f;
    LineFollow lo;
    lineFollowBegin(lo, fb, true);
    lineFollowStep(lo, p, fb, onLine(0.0f), 0, DT, t);
    for (int i = 0; i < 400 && t.speedRefMmS > 0.0f; ++i) {
        fb.distMm += 2.0f;
        lineFollowStep(lo, p, fb, allBlack(), 0, DT, t);
        if (lo.mode == LineFollow::Mode::OnFloor) {
            break;
        }
    }
    TEST_ASSERT_EQUAL(static_cast<int>(LineFollow::Mode::OnFloor), static_cast<int>(lo.mode));
    lineFollowStep(lo, p, fb, allBlack(), 0, DT, t);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 130.0f, t.speedRefMmS);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_line_to_the_left_steers_left_by_kp_times_the_error);
    RUN_TEST(test_the_steering_offset_is_clamped);
    RUN_TEST(test_the_speed_ramps_to_the_line_speed_and_is_a_reference_not_a_distance);
    RUN_TEST(test_a_lost_line_is_searched_for_toward_the_side_it_was_last_seen);
    RUN_TEST(test_the_search_gives_up_after_the_timeout);
    RUN_TEST(test_finding_the_line_again_ends_the_search);
    RUN_TEST(test_all_black_is_not_a_lost_line);
    RUN_TEST(test_all_white_on_the_ramp_is_ignored);
    RUN_TEST(test_a_line_gone_for_the_end_distance_ends_the_run);
    RUN_TEST(test_the_end_rule_is_off_when_the_line_was_never_seen);
    RUN_TEST(test_a_big_error_slows_the_robot_when_asked);
    RUN_TEST(test_black_floor_then_the_markers_frame_is_the_lines_end);
    RUN_TEST(test_black_running_on_without_a_frame_is_the_lines_end_too);
    RUN_TEST(test_black_the_line_comes_back_after_is_not_the_end);
    RUN_TEST(test_floor_that_reads_as_air_is_the_floor);
    RUN_TEST(test_the_end_is_told_nose_up_at_the_top_of_the_ramp);
    RUN_TEST(test_the_reference_position_is_the_odometer_unless_the_speed_is_held);
    RUN_TEST(test_a_held_speed_goes_on_at_the_reference_speed_while_the_robot_keeps_up);
    RUN_TEST(test_a_held_reference_starts_again_from_the_robot_after_a_search);
    RUN_TEST(test_a_bend_slows_the_line_and_the_floor_has_its_own_speed);
    RUN_TEST(test_with_no_floor_rule_black_is_never_the_end);
    return UNITY_END();
}
