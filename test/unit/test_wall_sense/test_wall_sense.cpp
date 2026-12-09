// ============================================================================
//  test_wall_sense.cpp  --  wallView(), wallCenterError(), wallSteerTrim() and sideEdgeStep()
//  tests. No hardware needed.
// ============================================================================

#include <initializer_list>
#include <unity.h>

#include "sense/WallEdge.h"
#include "sense/WallSense.h"

// Proportional only, wide pair tolerance: the tests that add the integral or the gate say so.
static WallParams params()
{
    WallParams p;
    p.sideMm = 150;
    p.frontMm = 250;
    p.centerDistMm = 100;
    p.pairTolMm = 1000;
    p.kp = 0.5f;
    p.ki = 0.0f;
    p.steerMaxDeg = 10.0f;
    return p;
}

static RobotState state(uint16_t f, uint16_t l, uint16_t r, uint8_t valid = 0x07)
{
    RobotState s;
    s.distFrontMm = f;
    s.distLeftMm = l;
    s.distRightMm = r;
    s.usValid = valid;
    return s;
}

static float trimOf(WallSteer &w, const RobotState &s, const WallParams &p, float headingDeg = 0.0f,
                    uint16_t dtMs = 10)
{
    return wallSteerTrim(w, wallView(s, p), p, headingDeg, dtMs);
}

// Valid bits: 0 front, 1 left, 2 right. A wall is nearer than its threshold, and only with an echo:
// without one the distance is stale and says nothing.
static void test_the_view_names_the_walls()
{
    static const struct {
        uint16_t f, l, r;
        uint8_t valid;
        bool front, left, right;
        const char *why;
    } rows[] = {{200, 100, 300, 0x07, true, true, false, "inside and outside the thresholds"},
                {250, 150, 150, 0x07, false, false, false, "the threshold itself is no wall"},
                {100, 10, 100, 0x05, true, false, true, "no echo on the left"},
                {0, 0, 0, 0x01, true, false, false, "front bit"},
                {0, 0, 0, 0x02, false, true, false, "left bit"},
                {0, 0, 0, 0x04, false, false, true, "right bit"},
                {0, 0, 0, 0x00, false, false, false, "no echo at all"}};
    for (const auto &row : rows) {
        const WallView v = wallView(state(row.f, row.l, row.r, row.valid), params());
        TEST_ASSERT_EQUAL_MESSAGE((row.valid & 0x01) != 0, v.frontValid, row.why);
        TEST_ASSERT_EQUAL_MESSAGE((row.valid & 0x02) != 0, v.leftValid, row.why);
        TEST_ASSERT_EQUAL_MESSAGE((row.valid & 0x04) != 0, v.rightValid, row.why);
        TEST_ASSERT_EQUAL_MESSAGE(row.front, v.front, row.why);
        TEST_ASSERT_EQUAL_MESSAGE(row.left, v.left, row.why);
        TEST_ASSERT_EQUAL_MESSAGE(row.right, v.right, row.why);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(row.f, v.frontMm, row.why);
    }
}

// Positive: right of centre. The corridor is twice the centre distance, 200 mm.
static void test_the_centre_error_comes_from_the_walls_that_agree()
{
    static const struct {
        uint16_t left, right, pairTol;
        bool known;
        float errorMm;
        const char *why;
    } rows[] = {{60, 100, 1000, true, -20, "both walls: nearer the left"},
                {120, 400, 1000, true, 20, "left wall only"},
                {400, 80, 1000, true, 20, "right wall only"},
                {400, 400, 1000, false, 0, "no wall"},
                {100, 100, 30, true, 0, "a pair summing to the corridor"},
                {115, 115, 30, true, 0, "the tolerance's edge"},
                {60, 100, 30, false, 0, "too narrow a pair"},
                {140, 100, 30, false, 0, "too wide a pair"},
                {60, 400, 5, true, -40, "the gate does not touch a single wall"}};
    for (const auto &row : rows) {
        WallParams p = params();
        p.pairTolMm = row.pairTol;
        float e = 0.0f;
        TEST_ASSERT_EQUAL_MESSAGE(
            row.known, wallCenterError(wallView(state(400, row.left, row.right), p), p, e),
            row.why);
        if (row.known) {
            TEST_ASSERT_EQUAL_FLOAT_MESSAGE(row.errorMm, e, row.why);
        }
    }
}

static void test_trim_steers_away_from_the_near_wall_up_to_the_limit()
{
    static const struct {
        uint16_t left, right;
        float trimDeg;
        WallMode mode;
    } rows[] = {{90, 110, -5.0f, WallMode::Both},     {20, 140, -10.0f, WallMode::Both},
                {140, 20, 10.0f, WallMode::Both},     {110, 400, 5.0f, WallMode::LeftOnly},
                {400, 90, 5.0f, WallMode::RightOnly}, {400, 400, 0.0f, WallMode::None}};
    WallSteer w;
    const WallParams p = params();
    for (const auto &row : rows) { // one robot: each change of walls restarts the filter
        float trim = 0.0f;
        for (int i = 0; i < 20; ++i) {
            trim = trimOf(w, state(400, row.left, row.right), p);
        }
        TEST_ASSERT_FLOAT_WITHIN(0.1f, row.trimDeg, trim);
        TEST_ASSERT_TRUE(w.mode == row.mode);
    }
}

static void test_filter_restarts_when_the_wall_set_changes()
{
    WallSteer w;
    WallParams p = params();
    p.kp = 1.0f;
    p.steerMaxDeg = 100.0f;
    for (int i = 0; i < 20; ++i) {
        trimOf(w, state(400, 60, 100), p); // both walls, err -20
    }
    // The right wall ends: error now comes from the left wall alone. No half-way blend.
    const float trim = trimOf(w, state(400, 130, 400), p);
    TEST_ASSERT_EQUAL_FLOAT(30.0f, trim);
    TEST_ASSERT_TRUE(w.mode == WallMode::LeftOnly);
}

// ---- The integral: the offset a proportional trim cannot remove --------------------------

static void test_an_offset_that_stays_makes_the_bias_grow()
{
    WallSteer w;
    WallParams p = params();
    p.ki = 0.06f;
    for (int i = 0; i < 100; ++i) {        // 1 s at 10 mm right of centre
        trimOf(w, state(400, 110, 90), p); // err +10
    }
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.06f * 10.0f * 1.0f, w.biasDeg);
}

static void test_a_zero_ki_learns_nothing()
{
    WallSteer w;
    const WallParams p = params();
    for (int i = 0; i < 100; ++i) {
        trimOf(w, state(400, 110, 90), p);
    }
    TEST_ASSERT_EQUAL_FLOAT(0.0f, w.biasDeg);
}

static void test_the_bias_is_clamped()
{
    WallSteer w;
    WallParams p = params();
    p.ki = 5.0f;
    p.biasMaxDeg = 4.0f;
    p.steerMaxDeg = 100.0f;
    p.kp = 0.0f;
    for (int i = 0; i < 500; ++i) {
        trimOf(w, state(400, 150, 50), p); // err +50 for 5 s
    }
    TEST_ASSERT_EQUAL_FLOAT(4.0f, w.biasDeg);
}

static void test_a_saturated_trim_does_not_wind_the_bias_up()
{
    WallSteer w;
    WallParams p = params();
    p.ki = 1.0f;
    p.kp = 1.0f;
    p.steerMaxDeg = 5.0f; // err 40 -> P alone is 40 deg: pinned from the first tick
    p.biasMaxDeg = 100.0f;
    for (int i = 0; i < 200; ++i) {
        trimOf(w, state(400, 140, 60), p);
    }
    TEST_ASSERT_EQUAL_FLOAT(5.0f, trimOf(w, state(400, 140, 60), p));
    TEST_ASSERT_TRUE(w.biasDeg < 1.0f);
}

static void test_the_bias_does_not_grow_with_no_wall_in_view()
{
    WallSteer w;
    WallParams p = params();
    p.ki = 1.0f;
    trimOf(w, state(400, 110, 90), p);
    const float learned = w.biasDeg;
    for (int i = 0; i < 100; ++i) {
        trimOf(w, state(400, 400, 400), p);
    }
    TEST_ASSERT_EQUAL_FLOAT(learned, w.biasDeg);
}

static void test_the_bias_is_held_through_a_gap_then_faded()
{
    for (const float sign : {1.0f, -1.0f}) {
        WallSteer w;
        WallParams p = params();
        p.biasHoldMs = 500;
        p.biasFadeDegPerS = 2.0f;
        w.biasDeg = sign * 3.0f;
        w.anchored = true;
        const auto drive = [&](int ticks, uint16_t left, uint16_t right) {
            float trim = 0.0f;
            for (int i = 0; i < ticks; ++i) {
                trim = trimOf(w, state(400, left, right), p);
            }
            return trim;
        };
        TEST_ASSERT_EQUAL_FLOAT(sign * 3.0f, drive(40, 400, 400)); // held, and still applied
        drive(1, 100, 100); // a wall confirms it: the hold starts again
        drive(50, 400, 400);
        TEST_ASSERT_EQUAL_FLOAT(sign * 3.0f, w.biasDeg);
        drive(100, 400, 400); // 1 s past the hold
        TEST_ASSERT_FLOAT_WITHIN(0.05f, sign * 1.0f, w.biasDeg);
        drive(300, 400, 400); // and it stops at zero
        TEST_ASSERT_EQUAL_FLOAT(0.0f, w.biasDeg);
    }
}

static void test_the_unseen_time_saturates()
{
    WallSteer w;
    const WallParams p = params();
    w.unseenMs = UINT16_MAX - 5;
    trimOf(w, state(400, 400, 400), p, 0.0f, 10);
    TEST_ASSERT_EQUAL_UINT16(UINT16_MAX, w.unseenMs);
    trimOf(w, state(400, 400, 400), p, 0.0f, 10);
    TEST_ASSERT_EQUAL_UINT16(UINT16_MAX, w.unseenMs);
}

static void test_a_turn_drops_the_bias_by_itself()
{
    WallSteer w;
    WallParams p = params();
    p.ki = 0.06f;
    for (int i = 0; i < 100; ++i) {
        trimOf(w, state(400, 110, 90), p, 0.0f);
    }
    TEST_ASSERT_TRUE(w.biasDeg > 0.1f);
    // Heading wanders by the trim's own authority: the bias stays.
    trimOf(w, state(400, 110, 90), p, 8.0f);
    TEST_ASSERT_TRUE(w.biasDeg > 0.1f);
    // A quarter turn: the reference is new, so what was learned is not valid.
    trimOf(w, state(400, 100, 100), p, 90.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, w.biasDeg);
    TEST_ASSERT_EQUAL_FLOAT(90.0f, w.anchorDeg);
}

static void test_the_heading_comparison_wraps_at_180()
{
    WallSteer w;
    WallParams p = params();
    p.ki = 0.06f;
    for (int i = 0; i < 100; ++i) {
        trimOf(w, state(400, 110, 90), p, 175.0f);
    }
    TEST_ASSERT_TRUE(w.biasDeg > 0.1f);
    trimOf(w, state(400, 110, 90), p, -175.0f); // 10 deg on, across the wrap
    TEST_ASSERT_TRUE(w.biasDeg > 0.1f);
}

static void test_reset()
{
    WallSteer w;
    w.mode = WallMode::LeftOnly;
    w.filtMm = 5.0f;
    w.biasDeg = 2.0f;
    w.anchored = true;
    wallSteerReset(w);
    TEST_ASSERT_TRUE(w.mode == WallMode::None);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, w.filtMm);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, w.biasDeg);
    TEST_ASSERT_FALSE(w.anchored);
}

// ---- sideEdgeStep: where a side wall begins or ends ------------------------------------------

static EdgeParams edgeParams()
{
    EdgeParams p;
    p.wallMaxMm = 200;
    p.openMinMm = 290;
    p.confirm = 2;
    return p;
}

// Feed a side reading every 10 mm of travel (each one fresh: it differs by a millimetre).
struct EdgeRun {
    SideEdge e;
    EdgeEvent ev;
    int events = 0;
    float dist = 0.0f;
    uint16_t jitter = 0;

    void feed(uint16_t mm, int n, bool valid = true)
    {
        for (int k = 0; k < n; ++k) {
            dist += 10.0f;
            jitter ^= 1u;
            EdgeEvent got;
            if (sideEdgeStep(e, valid, static_cast<uint16_t>(mm + jitter), dist, edgeParams(),
                             got)) {
                ev = got;
                ++events;
            }
        }
    }
};

static void test_a_wall_ending_or_beginning_is_an_edge_half_way_between_the_readings()
{
    static const struct {
        uint16_t first;
        int n1;
        uint16_t then;
        int n2;
        bool rising;
        float atMm;
        uint16_t wallMm;
    } rows[] = {{125, 10, 400, 3, false, 105.0f, 125}, {420, 5, 130, 4, true, 55.0f, 130}};
    for (const auto &row : rows) {
        EdgeRun r;
        r.feed(row.first, row.n1);
        r.feed(row.then, row.n2);
        TEST_ASSERT_EQUAL(1, r.events);
        TEST_ASSERT_EQUAL(row.rising, r.ev.rising);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, row.atMm, r.ev.distMm);
        TEST_ASSERT_UINT16_WITHIN(1, row.wallMm, r.ev.wallMm);
    }
}

// One stray reading is not an edge; nor is the beam half on a wall's end (between the thresholds).
static void test_a_stray_or_an_in_between_reading_is_no_edge()
{
    EdgeRun r;
    r.feed(125, 5);
    r.feed(400, 1);
    r.feed(125, 5);
    r.feed(250, 4);
    r.feed(125, 3);
    TEST_ASSERT_EQUAL(0, r.events);
}

// A reading that does not change is the sensor holding its last echo, not a new one; no echo says
// nothing.
static void test_only_fresh_valid_readings_count()
{
    SideEdge e;
    EdgeEvent ev;
    const EdgeParams p = edgeParams();
    TEST_ASSERT_FALSE(sideEdgeStep(e, true, 125, 0.0f, p, ev));
    TEST_ASSERT_FALSE(sideEdgeStep(e, true, 400, 10.0f, p, ev));
    TEST_ASSERT_FALSE(sideEdgeStep(e, true, 400, 20.0f, p, ev)); // the same echo held
    TEST_ASSERT_FALSE(sideEdgeStep(e, false, 401, 30.0f, p, ev));
    TEST_ASSERT_TRUE(sideEdgeStep(e, true, 401, 40.0f, p, ev));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.0f, ev.distMm);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_the_view_names_the_walls);
    RUN_TEST(test_the_centre_error_comes_from_the_walls_that_agree);
    RUN_TEST(test_trim_steers_away_from_the_near_wall_up_to_the_limit);
    RUN_TEST(test_filter_restarts_when_the_wall_set_changes);
    RUN_TEST(test_an_offset_that_stays_makes_the_bias_grow);
    RUN_TEST(test_a_zero_ki_learns_nothing);
    RUN_TEST(test_the_bias_is_clamped);
    RUN_TEST(test_a_saturated_trim_does_not_wind_the_bias_up);
    RUN_TEST(test_the_bias_does_not_grow_with_no_wall_in_view);
    RUN_TEST(test_the_bias_is_held_through_a_gap_then_faded);
    RUN_TEST(test_the_unseen_time_saturates);
    RUN_TEST(test_a_turn_drops_the_bias_by_itself);
    RUN_TEST(test_the_heading_comparison_wraps_at_180);
    RUN_TEST(test_reset);
    RUN_TEST(test_a_wall_ending_or_beginning_is_an_edge_half_way_between_the_readings);
    RUN_TEST(test_a_stray_or_an_in_between_reading_is_no_edge);
    RUN_TEST(test_only_fresh_valid_readings_count);
    return UNITY_END();
}
