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

static void test_black_white_and_mixed_follow_the_line_view()
{
    const uint16_t raw[IR_CHANNEL_COUNT] = {900, 900, 900, 900, 900, 900, 900, 900};
    TEST_ASSERT_EQUAL(static_cast<int>(B),
                      static_cast<int>(classifyFloor(viewOf(true, false), raw, 1010, 7)));
    TEST_ASSERT_EQUAL(static_cast<int>(W),
                      static_cast<int>(classifyFloor(viewOf(false, true), raw, 1010, 7)));
    TEST_ASSERT_EQUAL(static_cast<int>(X),
                      static_cast<int>(classifyFloor(viewOf(false, false), raw, 1010, 7)));
}

static void test_the_whole_array_saturated_is_air()
{
    const uint16_t raw[IR_CHANNEL_COUNT] = {1020, 1020, 1016, 1020, 1020, 1020, 1012, 1020};
    TEST_ASSERT_EQUAL(static_cast<int>(A),
                      static_cast<int>(classifyFloor(viewOf(true, false), raw, 1010, 7)));
}

static void test_the_tape_alone_is_not_air()
{
    // The black tape reads ~1020 on a few channels; the rest are the floor's ~1000.
    const uint16_t raw[IR_CHANNEL_COUNT] = {1002, 990, 1010, 1022, 1021, 1015, 992, 1004};
    TEST_ASSERT_EQUAL(static_cast<int>(B),
                      static_cast<int>(classifyFloor(viewOf(true, false), raw, 1010, 7)));
}

static void test_one_low_channel_does_not_hide_air()
{
    const uint16_t raw[IR_CHANNEL_COUNT] = {1020, 1020, 1020, 1020, 1020, 960, 1020, 1020};
    TEST_ASSERT_EQUAL(static_cast<int>(A),
                      static_cast<int>(classifyFloor(viewOf(false, false), raw, 1010, 7)));
}

static void test_air_can_be_switched_off()
{
    const uint16_t raw[IR_CHANNEL_COUNT] = {1023, 1023, 1023, 1023, 1023, 1023, 1023, 1023};
    TEST_ASSERT_EQUAL(static_cast<int>(B),
                      static_cast<int>(classifyFloor(viewOf(true, false), raw, 0, 7)));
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

static void test_the_marker_is_found_whichever_way_it_is_crossed()
{
    const Seg path[] = {{B, 80}, {W, 37}, {B, 118}, {W, 36}, {B, 50}};
    TEST_ASSERT_EQUAL(1, run(path, 5).markers);
}

static void test_a_long_white_start_tile_is_not_a_marker()
{
    const Seg path[] = {{W, 250}, {B, 118}, {W, 37}, {B, 30}};
    TEST_ASSERT_EQUAL(0, run(path, 4).markers);
}

static void test_frames_that_are_too_narrow_or_too_wide_are_not_a_marker()
{
    const Seg narrow[] = {{B, 100}, {W, 10}, {B, 118}, {W, 10}, {B, 30}};
    TEST_ASSERT_EQUAL(0, run(narrow, 5).markers);
    const Seg wide[] = {{B, 100}, {W, 90}, {B, 118}, {W, 90}, {B, 30}};
    TEST_ASSERT_EQUAL(0, run(wide, 5).markers);
}

static void test_a_centre_box_of_the_wrong_size_is_not_a_marker()
{
    const Seg small[] = {{B, 100}, {W, 36}, {B, 50}, {W, 37}, {B, 30}};
    TEST_ASSERT_EQUAL(0, run(small, 5).markers);
    const Seg big[] = {{B, 100}, {W, 36}, {B, 220}, {W, 37}, {B, 30}};
    TEST_ASSERT_EQUAL(0, run(big, 5).markers);
}

static void test_a_short_glitch_inside_the_black_box_does_not_break_the_marker()
{
    const Seg path[] = {{B, 100}, {W, 36}, {B, 60}, {W, 3}, {B, 55}, {W, 37}, {B, 30}};
    TEST_ASSERT_EQUAL(1, run(path, 7).markers);
}

static void test_a_glitch_in_the_frame_does_not_split_it()
{
    const Seg path[] = {{B, 100}, {W, 18}, {B, 3}, {W, 15}, {B, 118}, {W, 37}, {B, 30}};
    TEST_ASSERT_EQUAL(1, run(path, 7).markers);
}

static void test_edge_sweeps_do_not_change_the_run()
{
    // The edges are Mixed for a few mm each; they must neither end a run nor start one.
    const Seg path[] = {{B, 100}, {X, 4}, {W, 32}, {X, 4}, {B, 114}, {X, 4}, {W, 33}, {B, 30}};
    TEST_ASSERT_EQUAL(1, run(path, 8).markers);
}

static void test_two_markers_are_two_events()
{
    const Seg path[] = {{B, 100}, {W, 36},  {B, 118}, {W, 37}, {B, 200},
                        {W, 36},  {B, 118}, {W, 37},  {B, 30}};
    TEST_ASSERT_EQUAL(2, run(path, 9).markers);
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

static LineView lineViewOn()
{
    LineView v;
    v.onLine = true;
    return v;
}

static LineView lineViewBlack()
{
    LineView v;
    v.allBlack = true;
    return v;
}

static void test_no_handover_before_the_gap_even_on_a_line()
{
    BridgeHandover b;
    bridgeHandoverReset(b);
    for (float pos = 0.0f; pos < 100.0f; pos += 1.0f) {
        TEST_ASSERT_FALSE(bridgeHandoverStep(b, false, FloorClass::Mixed, lineViewOn(), pos, 4.0f));
    }
}

static void test_no_handover_while_over_the_gap()
{
    BridgeHandover b;
    bridgeHandoverReset(b);
    for (float pos = 0.0f; pos < 30.0f; pos += 1.0f) {
        TEST_ASSERT_FALSE(bridgeHandoverStep(b, true, FloorClass::Air, lineViewOn(), pos, 4.0f));
    }
}

static void test_the_dark_patch_after_the_gap_does_not_hand_over_and_the_line_after_it_does()
{
    BridgeHandover b;
    bridgeHandoverReset(b);
    bridgeHandoverStep(b, true, FloorClass::Air, lineViewBlack(), 100.0f, 4.0f);
    // 8 mm of bare dark floor after the air: not a line.
    for (float pos = 101.0f; pos <= 108.0f; pos += 1.0f) {
        TEST_ASSERT_FALSE(
            bridgeHandoverStep(b, true, FloorClass::Black, lineViewBlack(), pos, 4.0f));
    }
    TEST_ASSERT_TRUE(bridgeHandoverStep(b, true, FloorClass::Mixed, lineViewOn(), 109.0f, 4.0f));
}

static void test_a_line_right_at_the_trailing_edge_waits_for_the_minimum_distance()
{
    BridgeHandover b;
    bridgeHandoverReset(b);
    bridgeHandoverStep(b, true, FloorClass::Air, lineViewBlack(), 100.0f, 4.0f);
    TEST_ASSERT_FALSE(bridgeHandoverStep(b, true, FloorClass::Mixed, lineViewOn(), 101.0f, 4.0f));
    TEST_ASSERT_FALSE(bridgeHandoverStep(b, true, FloorClass::Mixed, lineViewOn(), 104.0f, 4.0f));
    TEST_ASSERT_TRUE(bridgeHandoverStep(b, true, FloorClass::Mixed, lineViewOn(), 105.0f, 4.0f));
}

static void test_air_again_restarts_the_wait()
{
    BridgeHandover b;
    bridgeHandoverReset(b);
    bridgeHandoverStep(b, true, FloorClass::Mixed, lineViewBlack(), 100.0f, 4.0f);
    bridgeHandoverStep(b, true, FloorClass::Air, lineViewBlack(), 103.0f, 4.0f);
    TEST_ASSERT_FALSE(bridgeHandoverStep(b, true, FloorClass::Mixed, lineViewOn(), 106.0f, 4.0f));
}

void setUp() {}
void tearDown() {}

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
static void test_the_finish_tile_meets_the_rule_a_rule_length_into_its_white()
{
    const Seg segs[] = {{B, 100}, {B, 17}, {X, 2}, {W, FINISH_WHITE_MM}, {B, 17}, {B, 50}};
    const WhiteResult r = whiteRun(segs, 6);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 119.0f + FINISH_WHITE_MIN_MM, r.reachedAtMm);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, FINISH_WHITE_MM, r.longestMm);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.lastMm);
}

// A marker's frames, at the longest their window allows, are not the finish: the black box
// between them is far longer than a glitch.
static void test_a_marker_is_never_the_finish()
{
    const Seg segs[] = {{B, 50},
                        {W, MARKER_B_FRAME_MAX_MM},
                        {B, MARKER_B_BOX_MM},
                        {W, MARKER_B_FRAME_MAX_MM},
                        {B, 50}};
    const WhiteResult r = whiteRun(segs, 5);
    TEST_ASSERT_TRUE(r.reachedAtMm < 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, MARKER_B_FRAME_MAX_MM, r.longestMm);
}

// A dark speck shorter than the glitch is bridged; a break as long as it ends the run.
static void test_a_short_break_is_bridged_and_a_long_one_ends_the_run()
{
    const Seg bridged[] = {{B, 20}, {W, 50}, {B, FINISH_GLITCH_MM - 2}, {W, 50}};
    const WhiteResult a = whiteRun(bridged, 4);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 100.0f + FINISH_GLITCH_MM - 2, a.longestMm);
    TEST_ASSERT_TRUE(a.reachedAtMm > 0.0f);

    const Seg broken[] = {{B, 20}, {W, 50}, {B, FINISH_GLITCH_MM + 2}, {W, 50}};
    const WhiteResult b = whiteRun(broken, 4);
    TEST_ASSERT_TRUE(b.reachedAtMm < 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 50.0f, b.longestMm);
}

// An edge (Mixed) or air breaks the white as black does.
static void test_mixed_and_air_break_the_white_too()
{
    const Seg mixed[] = {{W, 60}, {X, 20}, {W, 60}};
    TEST_ASSERT_TRUE(whiteRun(mixed, 3).reachedAtMm < 0.0f);
    const Seg air[] = {{W, 60}, {A, 20}, {W, 60}};
    TEST_ASSERT_TRUE(whiteRun(air, 3).reachedAtMm < 0.0f);
}

// Backing up shortens the run with the path; behind where the white began, it ends.
static void test_backing_up_shortens_the_run_and_behind_its_start_ends_it()
{
    const Seg back[] = {{B, 10}, {W, 60}, {W, -30}};
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 30.0f, whiteRun(back, 3).lastMm);
    const Seg behind[] = {{B, 10}, {W, 60}, {W, -30}, {B, -40}};
    TEST_ASSERT_EQUAL_FLOAT(0.0f, whiteRun(behind, 4).lastMm);
}

// Off white from the start: nothing.
static void test_no_white_no_run()
{
    const Seg segs[] = {{B, 300}, {X, 20}, {A, 30}};
    const WhiteResult r = whiteRun(segs, 3);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.longestMm);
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
    RUN_TEST(test_black_white_and_mixed_follow_the_line_view);
    RUN_TEST(test_the_whole_array_saturated_is_air);
    RUN_TEST(test_the_tape_alone_is_not_air);
    RUN_TEST(test_one_low_channel_does_not_hide_air);
    RUN_TEST(test_air_can_be_switched_off);
    RUN_TEST(test_the_measured_marker_is_found_once_with_its_centre);
    RUN_TEST(test_the_marker_is_found_whichever_way_it_is_crossed);
    RUN_TEST(test_a_long_white_start_tile_is_not_a_marker);
    RUN_TEST(test_frames_that_are_too_narrow_or_too_wide_are_not_a_marker);
    RUN_TEST(test_a_centre_box_of_the_wrong_size_is_not_a_marker);
    RUN_TEST(test_a_short_glitch_inside_the_black_box_does_not_break_the_marker);
    RUN_TEST(test_a_glitch_in_the_frame_does_not_split_it);
    RUN_TEST(test_edge_sweeps_do_not_change_the_run);
    RUN_TEST(test_two_markers_are_two_events);
    RUN_TEST(test_a_short_far_frame_counts_when_the_far_minimum_is_set);
    RUN_TEST(test_a_gap_is_reported_once_after_its_minimum_length);
    RUN_TEST(test_air_shorter_than_the_minimum_is_not_a_gap);
    RUN_TEST(test_a_marker_the_strip_and_the_gap_in_the_measured_order);
    RUN_TEST(test_reset_forgets_the_path);
    RUN_TEST(test_no_handover_before_the_gap_even_on_a_line);
    RUN_TEST(test_no_handover_while_over_the_gap);
    RUN_TEST(test_the_dark_patch_after_the_gap_does_not_hand_over_and_the_line_after_it_does);
    RUN_TEST(test_a_line_right_at_the_trailing_edge_waits_for_the_minimum_distance);
    RUN_TEST(test_air_again_restarts_the_wait);
    RUN_TEST(test_a_marker_still_under_way_is_pending_even_when_the_far_frame_is_short);
    RUN_TEST(test_nothing_is_pending_before_the_far_frame_or_on_a_bare_floor);
    RUN_TEST(test_a_marker_half_crossed_is_under_way_until_told);
    RUN_TEST(test_the_finish_tile_meets_the_rule_a_rule_length_into_its_white);
    RUN_TEST(test_a_marker_is_never_the_finish);
    RUN_TEST(test_a_short_break_is_bridged_and_a_long_one_ends_the_run);
    RUN_TEST(test_mixed_and_air_break_the_white_too);
    RUN_TEST(test_backing_up_shortens_the_run_and_behind_its_start_ends_it);
    RUN_TEST(test_no_white_no_run);
    RUN_TEST(test_a_floor_run_counts_black_and_the_line_ends_it);
    return UNITY_END();
}
