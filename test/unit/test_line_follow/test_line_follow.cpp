// ============================================================================
//  test_line_follow.cpp  --  the line follower: steering, searching, the ramp, both ends (ADR
//  0037).
// ============================================================================

#include <initializer_list>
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

static void test_a_line_to_the_left_steers_left_by_kp_times_the_error_up_to_the_limit()
{
    static const struct {
        float errMm, offsetDeg;
    } rows[] = {{10, 3}, {-30, -9}, {100, 15}, {-100, -15}};
    for (const auto &row : rows) {
        LineFollow lf;
        MotionFeedback fb;
        fb.headingDeg = 10.0f;
        lineFollowBegin(lf, fb, true);
        MotionTarget t;
        TEST_ASSERT_EQUAL(
            static_cast<int>(LineStatus::Following),
            static_cast<int>(lineFollowStep(lf, params(), fb, onLine(row.errMm), 0, DT, t)));
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f + row.offsetDeg, t.headingRefDeg); // CCW = left
        TEST_ASSERT_TRUE(t.newMove);
        lineFollowStep(lf, params(), fb, onLine(row.errMm), 0, DT, t);
        TEST_ASSERT_FALSE(t.newMove);
    }
}

static void test_the_speed_ramps_to_the_line_speed_or_slower_on_a_big_error()
{
    static const struct {
        float errMm, slowdownErrMm, speedMmS;
    } rows[] = {{0, 0, 130}, {20, 20, 65}};
    for (const auto &row : rows) {
        LineParams p = params();
        p.slowdownErrMm = row.slowdownErrMm;
        p.slowdownPct = 50;
        LineFollow lf;
        MotionFeedback fb;
        lineFollowBegin(lf, fb, true);
        MotionTarget t;
        for (int i = 0; i < 300; ++i) {
            lineFollowStep(lf, p, fb, onLine(row.errMm), 0, DT, t);
        }
        TEST_ASSERT_FLOAT_WITHIN(1.0f, row.speedMmS, t.speedRefMmS);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, fb.distMm, t.distRefMm); // a speed, not a distance
        TEST_ASSERT_FALSE(t.pivot);
    }
}

// A held speed moves the reference on, at most holdLagMm ahead of the robot, and starts again from
// the robot after a search.
static void test_a_held_speed_keeps_its_reference_near_the_robot()
{
    LineParams p = params();
    p.holdSpeed = true;
    p.accelMmS2 = 1e6f; // at speed from the first tick
    LineFollow lf;
    MotionFeedback fb;
    fb.distMm = 500.0f;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    lineFollowStep(lf, p, fb, onLine(0.0f), 0, DT, t);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 501.3f, t.distRefMm);
    for (int i = 0; i < 100; ++i) { // the robot stands
        lineFollowStep(lf, p, fb, onLine(0.0f), 0, DT, t);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 500.0f + p.holdLagMm, t.distRefMm);
    fb.distMm = 400.0f;
    lineFollowStep(lf, p, fb, allWhite(), 0, DT, t); // lost
    lineFollowStep(lf, p, fb, onLine(0.0f), 0, DT, t);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 400.0f, t.distRefMm);
}

// Stopped to search there is nothing to hold, and the wound-up integral is dropped once.
static void test_stopping_to_search_lets_go_of_the_distance_reference()
{
    LineParams p = params();
    p.holdSpeed = true;
    p.holdLagMm = 20.0f;
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    for (int i = 0; i < 100; ++i) {
        lineFollowStep(lf, p, fb, onLine(0.0f), 0, DT, t);
    }
    int restarts = 0;
    for (int i = 0; i < 100; ++i) {
        lineFollowStep(lf, p, fb, allWhite(), 0, DT, t);
        restarts += t.newMove ? 1 : 0;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, t.speedRefMmS);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, fb.distMm, t.distRefMm);
    TEST_ASSERT_EQUAL(1, restarts);
}

static void test_a_lost_line_is_searched_for_toward_the_side_it_was_last_seen()
{
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    MotionTarget t;
    lineFollowStep(lf, params(), fb, onLine(-12.0f), 0, DT, t); // last seen on the right
    LineStatus st = lineFollowStep(lf, params(), fb, allWhite(), 0, DT, t);
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Searching), static_cast<int>(st));
    TEST_ASSERT_TRUE(t.yawRateRefDps < 0.0f); // clockwise
    TEST_ASSERT_TRUE(t.headingRefDeg < fb.headingDeg);
    st = lineFollowStep(lf, params(), fb, onLine(3.0f), 0, DT, t);
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Following), static_cast<int>(st));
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

// With the line gone for endLostMm the run ends, but only if there ever was a line.
static void test_a_line_gone_for_the_end_distance_ends_the_run()
{
    for (const bool seen : {true, false}) {
        LineParams p = params();
        p.endLostMm = 100.0f;
        p.searchSpeedMmS = 60.0f;
        LineFollow lf;
        MotionFeedback fb;
        lineFollowBegin(lf, fb, seen);
        MotionTarget t;
        LineStatus st = LineStatus::Following;
        for (int i = 0; i < 2000 && st != LineStatus::Ended; ++i) {
            fb.distMm += t.speedRefMmS * 0.01f; // it gets there by the speed it asks for
            st = lineFollowStep(lf, p, fb, allWhite(), 0, DT, t);
        }
        TEST_ASSERT_EQUAL(seen, st == LineStatus::Ended);
    }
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

// Black past the board, then what follows. Section B's floor read 1019-1023, "air", on the robot
// (2026-12-04), and the ramp up into it ends on the entry tile with the robot still nose-up.
static void test_what_after_the_line_is_the_floor_and_what_is_not()
{
    struct Leg {
        FloorClass floor;
        float mm;
    };
    static const struct {
        Leg legs[4];
        bool floorRule;
        int16_t incline;
        LineStatus want;
        const char *why;
    } rows[] = {
        {{{FloorClass::Black, 80}}, true, 0, LineStatus::OnFloor, "black running on"},
        {{{FloorClass::Black, 8}, {FloorClass::Air, 30}, {FloorClass::White, 1}},
         true,
         0,
         LineStatus::OnFloor,
         "floor that reads as air"},
        {{{FloorClass::Black, 35}, {FloorClass::White, 1}},
         true,
         3000,
         LineStatus::OnFloor,
         "nose-up at the top of the ramp"},
        // A seam or a dip: the line comes back, and the later white is a lost line again.
        {{{FloorClass::Black, 30}, {FloorClass::Mixed, 20}, {FloorClass::White, 1}},
         true,
         0,
         LineStatus::Searching,
         "a dark patch the line comes back after"},
        {{{FloorClass::Black, 300}}, false, 0, LineStatus::Following, "no floor rule"},
    };
    for (const auto &row : rows) {
        const LineParams p = row.floorRule ? floorParams() : params();
        LineFollow lf;
        MotionFeedback fb;
        lineFollowBegin(lf, fb, true);
        LineStatus st = over(lf, p, fb, onLine(0.0f), FloorClass::Mixed, 50.0f, row.incline);
        for (const Leg &leg : row.legs) {
            if (leg.mm == 0.0f) {
                break;
            }
            const LineView v = leg.floor == FloorClass::Mixed   ? onLine(0.0f)
                               : leg.floor == FloorClass::White ? allWhite()
                                                                : allBlack();
            st = over(lf, p, fb, v, leg.floor, leg.mm, row.incline);
        }
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(row.want), static_cast<int>(st), row.why);
    }
}

// Off Section A the gap and the board read as the line's end does: in the start zone the line is
// neither over nor searched for, and the robot holds the way it left.
static void test_the_start_of_the_line_neither_ends_nor_is_searched()
{
    LineParams p = floorParams();
    p.startZoneMm = 500.0f;
    LineFollow lf;
    MotionFeedback fb;
    lineFollowBegin(lf, fb, true);
    lineFollowStartZone(lf, fb, 30.0f);
    over(lf, p, fb, onLine(10.0f), FloorClass::Mixed, 20.0f);
    over(lf, p, fb, allBlack(), FloorClass::Black, 80.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::Following),
                      static_cast<int>(over(lf, p, fb, allWhite(), FloorClass::White, 100.0f)));
    MotionTarget t;
    lineFollowStep(lf, p, fb, allWhite(), FloorClass::White, 0, DT, t);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 30.0f, t.headingRefDeg);

    over(lf, p, fb, onLine(0.0f), FloorClass::Mixed, 400.0f); // past the zone: as ever
    over(lf, p, fb, allBlack(), FloorClass::Black, 35.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(LineStatus::OnFloor),
                      static_cast<int>(over(lf, p, fb, allWhite(), FloorClass::White, 1.0f)));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_line_to_the_left_steers_left_by_kp_times_the_error_up_to_the_limit);
    RUN_TEST(test_the_speed_ramps_to_the_line_speed_or_slower_on_a_big_error);
    RUN_TEST(test_a_held_speed_keeps_its_reference_near_the_robot);
    RUN_TEST(test_stopping_to_search_lets_go_of_the_distance_reference);
    RUN_TEST(test_a_lost_line_is_searched_for_toward_the_side_it_was_last_seen);
    RUN_TEST(test_the_search_gives_up_after_the_timeout);
    RUN_TEST(test_all_black_is_not_a_lost_line);
    RUN_TEST(test_all_white_on_the_ramp_is_ignored);
    RUN_TEST(test_a_line_gone_for_the_end_distance_ends_the_run);
    RUN_TEST(test_black_floor_then_the_markers_frame_is_the_lines_end);
    RUN_TEST(test_what_after_the_line_is_the_floor_and_what_is_not);
    RUN_TEST(test_the_start_of_the_line_neither_ends_nor_is_searched);
    return UNITY_END();
}
