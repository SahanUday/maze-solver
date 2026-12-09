// ============================================================================
//  test_floor_pattern.cpp  --  classifyFloor(), the marker / gap detector and the white run that
//  finds Section B's finish. No hardware needed.
//  The proportions are the ones measured on the robot's marker: white ~36, black ~118, white ~37
//  mm.
// ============================================================================

#include <unity.h>

#include "mission/MarkerExit.h"
#include "sense/FloorPattern.h"
#include "spec/fixed/Hardware.h"
#include "spec/tuning/FloorPattern.h"

static PatternParams params()
{
    PatternParams p;
    p.frameMinMm = 25.0f;
    p.frameMaxMm = 55.0f;
    p.centreMinMm = 95.0f;
    p.centreMaxMm = 140.0f;
    p.gapMinMm = 12.0f;
    p.glitchMm = 4.0f;
    return p;
}

struct Seg {
    FloorClass cls;
    float lengthMm;
};

struct Result {
    int markers = 0;
    int gaps = 0;
    float markerCentreMm = 0.0f;
    float markerAtMm = 0.0f;
    float gapAtMm = 0.0f;
};

// Drive the detector along `segs`, one sweep per millimetre.
static Result run(const Seg *segs, int n, const PatternParams &p = params())
{
    FloorPattern f;
    floorPatternReset(f);
    Result r;
    float pos = 0.0f;
    for (int i = 0; i < n; ++i) {
        for (float x = 0.0f; x < segs[i].lengthMm; x += 1.0f, pos += 1.0f) {
            float centre = 0.0f;
            const PatternEvent e = floorPatternStep(f, segs[i].cls, pos, p, centre);
            if (e == PatternEvent::Marker) {
                ++r.markers;
                r.markerCentreMm = centre;
                r.markerAtMm = pos;
            } else if (e == PatternEvent::Gap) {
                ++r.gaps;
                r.gapAtMm = pos;
            }
        }
    }
    return r;
}

constexpr FloorClass B = FloorClass::Black;
constexpr FloorClass W = FloorClass::White;
constexpr FloorClass A = FloorClass::Air;
constexpr FloorClass X = FloorClass::Mixed;

// ---- classifyFloor ---------------------------------------------------------------

static LineView viewOf(bool black, bool white)
{
    LineView v;
    v.allBlack = black;
    v.allWhite = white;
    v.onLine = !black && !white;
    return v;
}

// The tape reads ~1020 on a few channels over the floor's ~1000; air saturates the whole array.
static void test_the_floor_class_from_the_line_view_and_the_raw_array()
{
    static const struct {
        uint16_t raw[IR_CHANNEL_COUNT];
        bool black, white;
        uint16_t airCounts;
        FloorClass want;
        const char *why;
    } rows[] = {
        {{900, 900, 900, 900, 900, 900, 900, 900}, true, false, 1010, B, "all black"},
        {{900, 900, 900, 900, 900, 900, 900, 900}, false, true, 1010, W, "all white"},
        {{900, 900, 900, 900, 900, 900, 900, 900}, false, false, 1010, X, "neither"},
        {{1020, 1020, 1016, 1020, 1020, 1020, 1012, 1020}, true, false, 1010, A, "saturated"},
        {{1002, 990, 1010, 1022, 1021, 1015, 992, 1004}, true, false, 1010, B, "the tape alone"},
        {{1020, 1020, 1020, 1020, 1020, 960, 1020, 1020}, false, false, 1010, A, "one channel low"},
        {{1023, 1023, 1023, 1023, 1023, 1023, 1023, 1023}, true, false, 0, B, "air switched off"},
    };
    for (const auto &row : rows) {
        const LineView v = viewOf(row.black, row.white);
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(row.want),
                                  static_cast<int>(classifyFloor(v, row.raw, row.airCounts, 7)),
                                  row.why);
    }
}

// ---- the marker ------------------------------------------------------------------

static void test_the_measured_marker_is_found_once_with_its_centre()
{
    const Seg path[] = {{B, 100}, {W, 36}, {B, 118}, {W, 37}, {B, 30}};
    const Result r = run(path, 5);
    TEST_ASSERT_EQUAL(1, r.markers);
    // The black box ran from 136 to 254: its middle is 195.
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 195.0f, r.markerCentreMm);
    // Reported as the far frame reaches its minimum width (25 mm into it).
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 254.0f + 25.0f, r.markerAtMm);
}

static void test_only_a_marker_shaped_crossing_is_a_marker()
{
    static const struct {
        Seg path[9];
        int markers;
        const char *why;
    } rows[] = {
        {{{B, 80}, {W, 37}, {B, 118}, {W, 36}, {B, 50}}, 1, "crossed the other way"},
        {{{W, 250}, {B, 118}, {W, 37}, {B, 30}}, 0, "a long white start tile"},
        {{{B, 100}, {W, 10}, {B, 118}, {W, 10}, {B, 30}}, 0, "frames too narrow"},
        {{{B, 100}, {W, 90}, {B, 118}, {W, 90}, {B, 30}}, 0, "frames too wide"},
        {{{B, 100}, {W, 36}, {B, 50}, {W, 37}, {B, 30}}, 0, "box too small"},
        {{{B, 100}, {W, 36}, {B, 220}, {W, 37}, {B, 30}}, 0, "box too big"},
        {{{B, 100}, {W, 36}, {B, 60}, {W, 3}, {B, 55}, {W, 37}, {B, 30}}, 1, "glitch in the box"},
        {{{B, 100}, {W, 18}, {B, 3}, {W, 15}, {B, 118}, {W, 37}, {B, 30}}, 1, "glitch in a frame"},
        // The edges are Mixed for a few mm each: they neither end a run nor start one.
        {{{B, 100}, {X, 4}, {W, 32}, {X, 4}, {B, 114}, {X, 4}, {W, 33}, {B, 30}}, 1, "edges"},
        {{{B, 100}, {W, 36}, {B, 118}, {W, 37}, {B, 200}, {W, 36}, {B, 118}, {W, 37}, {B, 30}},
         2,
         "two markers"},
    };
    for (const auto &row : rows) {
        TEST_ASSERT_EQUAL_MESSAGE(row.markers, run(row.path, 9).markers, row.why);
    }
}

static void test_a_short_far_frame_counts_when_the_far_minimum_is_set()
{
    // The robot stops with only 15 mm of the far frame under the array.
    const Seg path[] = {{B, 100}, {W, 36}, {B, 118}, {W, 15}};
    TEST_ASSERT_EQUAL(0, run(path, 4).markers);
    PatternParams p = params();
    p.farFrameMinMm = 12.0f;
    const Result r = run(path, 4, p);
    TEST_ASSERT_EQUAL(1, r.markers);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 100.0f + 36.0f + 59.0f, r.markerCentreMm);
}

static void test_a_marker_still_under_way_is_pending_even_when_the_far_frame_is_short()
{
    PatternParams p = params();
    FloorPattern f;
    floorPatternReset(f);
    float centre = 0.0f;
    float pos = 0.0f;
    const Seg path[] = {{B, 100}, {W, 36}, {B, 118}, {W, 6}};
    for (const Seg &seg : path) {
        for (float x = 0.0f; x < seg.lengthMm; x += 1.0f, pos += 1.0f) {
            TEST_ASSERT_EQUAL(static_cast<int>(PatternEvent::None),
                              static_cast<int>(floorPatternStep(f, seg.cls, pos, p, centre)));
        }
    }
    TEST_ASSERT_TRUE(floorPatternMarkerPending(f, p, pos, centre));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 100.0f + 36.0f + 59.0f, centre);
}

static void test_nothing_is_pending_before_the_far_frame_or_on_a_bare_floor()
{
    PatternParams p = params();
    FloorPattern f;
    floorPatternReset(f);
    float centre = 0.0f;
    float pos = 0.0f;
    const Seg path[] = {{B, 100}, {W, 36}, {B, 60}}; // the box is not done yet
    for (const Seg &seg : path) {
        for (float x = 0.0f; x < seg.lengthMm; x += 1.0f, pos += 1.0f) {
            floorPatternStep(f, seg.cls, pos, p, centre);
        }
    }
    TEST_ASSERT_FALSE(floorPatternMarkerPending(f, p, pos, centre));
    FloorPattern g;
    floorPatternReset(g);
    TEST_ASSERT_FALSE(floorPatternMarkerPending(g, p, 10.0f, centre));
}

// Crossing the marker, with the box begun or the far frame too short to tell, the marker is under
// way and the latest point it is told is known; before the box, on a white board, or once told, it
// is not.
static void test_a_marker_half_crossed_is_under_way_until_told()
{
    PatternParams p = params();
    p.farFrameMinMm = 12.0f;
    const float told = p.farFrameMinMm + p.glitchMm;
    struct Case {
        Seg path[4];
        int segs;
        bool underWay;
        float tellByMm;
    } cases[] = {
        {{{B, 100}, {W, 20}}, 2, false, 0.0f}, // still on the near frame
        {{{B, 100}, {W, 36}, {B, 60}}, 3, true, 136.0f + p.centreMaxMm + told}, // on the box
        {{{B, 100}, {W, 36}, {B, 118}, {W, 6}}, 4, true, 254.0f + told},        // far frame short
        {{{B, 100}, {W, 36}, {B, 118}, {W, 20}}, 4, false, 0.0f},               // told
        {{{B, 100}, {W, 150}, {B, 30}}, 3, false, 0.0f},                        // a white board
    };
    for (const Case &c : cases) {
        FloorPattern f;
        floorPatternReset(f);
        float centre = 0.0f;
        float pos = 0.0f;
        for (int k = 0; k < c.segs; ++k) {
            for (float x = 0.0f; x < c.path[k].lengthMm; x += 1.0f, pos += 1.0f) {
                floorPatternStep(f, c.path[k].cls, pos, p, centre);
            }
        }
        float tellByMm = -1.0f;
        TEST_ASSERT_EQUAL(c.underWay, floorPatternMarkerUnderWay(f, p, tellByMm));
        if (c.underWay) {
            TEST_ASSERT_FLOAT_WITHIN(1.5f, c.tellByMm, tellByMm);
        }
    }
}

// ---- the gap ---------------------------------------------------------------------

static void test_a_gap_is_reported_once_after_its_minimum_length()
{
    const Seg path[] = {{B, 100}, {A, 21}, {W, 40}};
    const Result r = run(path, 3);
    TEST_ASSERT_EQUAL(1, r.gaps);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 100.0f + 12.0f, r.gapAtMm);
}

static void test_air_shorter_than_the_minimum_is_not_a_gap()
{
    const Seg path[] = {{B, 100}, {A, 8}, {B, 40}};
    TEST_ASSERT_EQUAL(0, run(path, 3).gaps);
}

static void test_a_marker_the_strip_and_the_gap_in_the_measured_order()
{
    const Seg path[] = {{B, 105}, {W, 36}, {B, 118}, {W, 37}, {B, 20}, {A, 21}, {B, 2}, {W, 60}};
    const Result r = run(path, 8);
    TEST_ASSERT_EQUAL(1, r.markers);
    TEST_ASSERT_EQUAL(1, r.gaps);
    TEST_ASSERT_TRUE(r.gapAtMm > r.markerAtMm);
}

static void test_reset_forgets_the_path()
{
    FloorPattern f;
    floorPatternReset(f);
    float centre = 0.0f;
    const PatternParams p = params();
    for (int i = 0; i < 100; ++i) {
        floorPatternStep(f, W, static_cast<float>(i), p, centre);
    }
    floorPatternReset(f);
    TEST_ASSERT_FALSE(f.started);
    TEST_ASSERT_EQUAL(0, f.doneCount);
}

// ---- the handover to the line follower, after the gap --------------------------------------

// After the air: bare dark floor is not a line, and a line counts only the minimum distance on.
static void test_the_line_takes_over_only_a_way_past_the_gap()
{
    struct Sweep {
        bool gapSeen;
        FloorClass cls;
        bool onLine;
        float pos;
        bool handover;
    };
    static const struct {
        Sweep sweeps[5];
        int n;
        const char *why;
    } rows[] = {
        {{{false, X, true, 0, false}, {false, X, true, 99, false}}, 2, "no gap yet"},
        {{{true, A, true, 0, false}, {true, A, true, 30, false}}, 2, "over the gap"},
        {{{true, A, false, 100, false},
          {true, B, false, 101, false},
          {true, B, false, 108, false},
          {true, X, true, 109, true}},
         4,
         "the dark patch, then the line"},
        {{{true, A, false, 100, false},
          {true, X, true, 101, false},
          {true, X, true, 104, false},
          {true, X, true, 105, true}},
         4,
         "a line right at the trailing edge waits"},
        {{{true, X, false, 100, false}, {true, A, false, 103, false}, {true, X, true, 106, false}},
         3,
         "air again restarts the wait"},
    };
    for (const auto &row : rows) {
        BridgeHandover b;
        bridgeHandoverReset(b);
        for (int i = 0; i < row.n; ++i) {
            const Sweep &s = row.sweeps[i];
            LineView v;
            v.onLine = s.onLine;
            v.allBlack = !s.onLine;
            TEST_ASSERT_EQUAL_MESSAGE(
                s.handover, bridgeHandoverStep(b, s.gapSeen, s.cls, v, s.pos, 4.0f), row.why);
        }
    }
}

// ---- WhiteRun: Section B's finish -------------------------------------------------

struct WhiteResult {
    float longestMm = 0.0f;
    float reachedAtMm = -1.0f; // where the run first reached `ruleMm`; -1 never
    float lastMm = 0.0f;       // the run at the end of the path
};

// Drive the white run along `segs`, one sweep per millimetre (backwards for a negative length).
static WhiteResult whiteRun(const Seg *segs, int n, float ruleMm = FINISH_WHITE_MIN_MM,
                            float glitchMm = FINISH_GLITCH_MM)
{
    WhiteRun r;
    whiteRunReset(r);
    WhiteResult out;
    float pos = 0.0f;
    for (int i = 0; i < n; ++i) {
        const float step = segs[i].lengthMm < 0.0f ? -1.0f : 1.0f;
        const float len = segs[i].lengthMm < 0.0f ? -segs[i].lengthMm : segs[i].lengthMm;
        for (float x = 0.0f; x < len; x += 1.0f) {
            pos += step;
            const float run = whiteRunStep(r, segs[i].cls, pos, glitchMm);
            if (run > out.longestMm) {
                out.longestMm = run;
            }
            if (out.reachedAtMm < 0.0f && run >= ruleMm) {
                out.reachedAtMm = pos;
            }
            out.lastMm = run;
        }
    }
    return out;
}

// The tile as measured: the floor, its tape edge, a Mixed sweep at the white's edge, 215 mm of
// white. The rule is met FINISH_WHITE_MIN_MM after the white began; past it the run ends.
// The tile as measured: the floor, its tape edge, a Mixed sweep at the white's edge, 215 mm of
// white. The rule is met FINISH_WHITE_MIN_MM after the white began; past it the run ends.
static void test_the_finish_tile_meets_the_rule_a_rule_length_into_its_white()
{
    const Seg segs[] = {{B, 100}, {B, 17}, {X, 2}, {W, FINISH_WHITE_MM}, {B, 17}, {B, 50}};
    const WhiteResult r = whiteRun(segs, 6);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 119.0f + FINISH_WHITE_MIN_MM, r.reachedAtMm);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, FINISH_WHITE_MM, r.longestMm);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.lastMm);
}

// What breaks the white: black past a glitch, an edge or air. A marker's frames, at the longest
// their window allows, are never the finish.
static void test_only_unbroken_white_meets_the_finish_rule()
{
    static const struct {
        Seg path[5];
        bool met;
        float longestMm;
        const char *why;
    } rows[] = {
        {{{B, 50}, {W, MARKER_FRAME_MAX_MM}, {B, MARKER_BOX_MM}, {W, MARKER_FRAME_MAX_MM}, {B, 50}},
         false,
         MARKER_FRAME_MAX_MM,
         "a marker"},
        {{{B, 20}, {W, 50}, {B, FINISH_GLITCH_MM - 2}, {W, 50}},
         true,
         100 + FINISH_GLITCH_MM - 2,
         "a dark speck is bridged"},
        {{{B, 20}, {W, 50}, {B, FINISH_GLITCH_MM + 2}, {W, 50}}, false, 50, "a long break"},
        {{{W, 60}, {X, 20}, {W, 60}}, false, 60, "an edge breaks it"},
        {{{W, 60}, {A, 20}, {W, 60}}, false, 60, "air breaks it"},
        {{{B, 300}, {X, 20}, {A, 30}}, false, 0, "no white at all"},
    };
    for (const auto &row : rows) {
        const WhiteResult r = whiteRun(row.path, 5);
        TEST_ASSERT_EQUAL_MESSAGE(row.met, r.reachedAtMm >= 0.0f, row.why);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(2.0f, row.longestMm, r.longestMm, row.why);
    }
}

// Backing up shortens the run with the path; behind where the white began, it ends.
static void test_backing_up_shortens_the_run_and_behind_its_start_ends_it()
{
    const Seg back[] = {{B, 10}, {W, 60}, {W, -30}};
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 30.0f, whiteRun(back, 3).lastMm);
    const Seg behind[] = {{B, 10}, {W, 60}, {W, -30}, {B, -40}};
    TEST_ASSERT_EQUAL_FLOAT(0.0f, whiteRun(behind, 4).lastMm);
}

// FloorRun counts any class: black floor, a white glitch in it bridged, the line (Mixed) ending it.
static void test_a_floor_run_counts_black_and_the_line_ends_it()
{
    FloorRun r;
    floorRunReset(r);
    float run = 0.0f;
    float pos = 0.0f;
    auto feed = [&](FloorClass c, float mm) {
        for (float x = 0.0f; x < mm; x += 1.0f) {
            pos += 1.0f;
            run = floorRunStep(r, FloorClass::Black, c, pos, 4.0f);
        }
    };
    feed(FloorClass::Mixed, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, run);
    feed(FloorClass::Black, 20.0f);
    feed(FloorClass::White, 2.0f); // a glitch: bridged
    feed(FloorClass::Black, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 31.0f, run);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 11.0f, r.startMm);
    feed(FloorClass::Mixed, 5.0f); // the line back, for longer than a glitch
    TEST_ASSERT_EQUAL_FLOAT(0.0f, run);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_the_floor_class_from_the_line_view_and_the_raw_array);
    RUN_TEST(test_the_measured_marker_is_found_once_with_its_centre);
    RUN_TEST(test_only_a_marker_shaped_crossing_is_a_marker);
    RUN_TEST(test_a_short_far_frame_counts_when_the_far_minimum_is_set);
    RUN_TEST(test_a_marker_still_under_way_is_pending_even_when_the_far_frame_is_short);
    RUN_TEST(test_nothing_is_pending_before_the_far_frame_or_on_a_bare_floor);
    RUN_TEST(test_a_marker_half_crossed_is_under_way_until_told);
    RUN_TEST(test_a_gap_is_reported_once_after_its_minimum_length);
    RUN_TEST(test_air_shorter_than_the_minimum_is_not_a_gap);
    RUN_TEST(test_a_marker_the_strip_and_the_gap_in_the_measured_order);
    RUN_TEST(test_reset_forgets_the_path);
    RUN_TEST(test_the_line_takes_over_only_a_way_past_the_gap);
    RUN_TEST(test_the_finish_tile_meets_the_rule_a_rule_length_into_its_white);
    RUN_TEST(test_only_unbroken_white_meets_the_finish_rule);
    RUN_TEST(test_backing_up_shortens_the_run_and_behind_its_start_ends_it);
    RUN_TEST(test_a_floor_run_counts_black_and_the_line_ends_it);
    return UNITY_END();
}
