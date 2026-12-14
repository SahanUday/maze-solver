// ============================================================================
//  test_line_profile.cpp  --  the line's recorded shape and the speed it allows ahead
//  (motion/LineProfile.h).
// ============================================================================

#include <stdio.h>
#include <unity.h>

#include "motion/LineProfile.h"

void setUp(void) {}
void tearDown(void) {}

// A line driven from 1000 mm on the odometer, heading 170 at its start: straight for 600 mm, a
// 90 degree left bend over 180 mm (through the +/-180 wrap), then straight on.
static float lineHeading(float along)
{
    const float turned = along < 600.0f ? 0.0f : (along < 780.0f ? (along - 600.0f) * 0.5f : 90.0f);
    return headingWrapDeg(170.0f + turned);
}

static LineProfile recorded(float lengthMm)
{
    LineProfileRec rec;
    lineProfileRecPut(rec, 1000.0f, 0.0f); // not begun: nothing
    lineProfileRecBegin(rec, 1000.0f, lineHeading(0.0f));
    for (int mm = 0; mm <= static_cast<int>(lengthMm); mm += 5) {
        const float a = static_cast<float>(mm);
        lineProfileRecPut(rec, 1000.0f + a, lineHeading(a));
    }
    return rec.profile;
}

static void test_the_record_is_the_heading_every_step_from_the_start()
{
    const LineProfile p = recorded(1500.0f);
    TEST_ASSERT_EQUAL(1500 / LINE_PROFILE_STEP_MM + 1, p.count);
    TEST_ASSERT_EQUAL(0, p.heading[0]);
    TEST_ASSERT_EQUAL(0, p.heading[10]);                          // 600 mm: the bend begins
    TEST_ASSERT_INT_WITHIN(1, 15, p.heading[11]);                 // 660 mm: 30 degrees
    TEST_ASSERT_EQUAL(45, p.heading[20]);                         // past it: 90 degrees
    TEST_ASSERT_EQUAL(LINE_PROFILE_MAX, recorded(9000.0f).count); // a longer line: as far as fits

    // Round past 180 degrees from the start, it goes on counting: not back from -180.
    LineProfileRec r;
    lineProfileRecBegin(r, 0.0f, 0.0f);
    const float turned[] = {0.0f, 90.0f, 170.0f, -150.0f};
    for (uint8_t i = 0; i < 4; ++i) {
        lineProfileRecPut(r, static_cast<float>(i) * LINE_PROFILE_STEP_MM, turned[i]);
    }
    TEST_ASSERT_EQUAL(105, r.profile.heading[3]); // 210 degrees
}

static void test_the_speed_falls_for_a_bend_by_its_sharpness_and_rises_after()
{
    const LineProfile p = recorded(1500.0f);
    LineProfileUse u;
    u.turnDps = 150.0f;
    u.minMmS = 100.0f;
    u.decelMmS2 = 1000.0f;
    u.aheadMm = 600.0f;
    struct Row {
        float along, cap;
    };
    // The bend turns 30 degrees in each step from 600 to 780 mm: 150 deg/s at 300 mm/s.
    const Row rows[] = {
        {0.0f, 700.0f},                      // braking from 700 needs only 200 mm
        {500.0f, 538.5f},                    // 100 mm left: sqrt(300^2 + 2*1000*100)
        {620.0f, 300.0f},                    // in the bend
        {770.0f, 300.0f}, {1000.0f, 700.0f}, // out of it
    };
    for (const Row &r : rows) {
        char msg[24];
        snprintf(msg, sizeof msg, "at %.0f", static_cast<double>(r.along));
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1.0f, r.cap, lineProfileSpeedCap(p, u, r.along, 700.0f),
                                         msg);
    }
    // A gentler turn is taken faster; the cap goes no lower than its least.
    LineProfileUse slow = u;
    slow.turnDps = 30.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 100.0f, lineProfileSpeedCap(p, slow, 620.0f, 700.0f));
    // Not used, or nothing recorded: the speed as asked.
    LineProfileUse off = u;
    off.turnDps = 0.0f;
    TEST_ASSERT_EQUAL_FLOAT(700.0f, lineProfileSpeedCap(p, off, 620.0f, 700.0f));
    TEST_ASSERT_EQUAL_FLOAT(700.0f, lineProfileSpeedCap(LineProfile{}, u, 620.0f, 700.0f));
}

static void test_the_steering_leads_by_the_turn_ahead_in_the_record()
{
    const LineProfile p = recorded(1500.0f);
    LineProfileUse u;
    u.turnDps = 150.0f;
    u.steerLeadMm = 60.0f;
    u.steerMaxDeg = 25.0f;
    struct Row {
        float along, steer;
    };
    const Row rows[] = {
        {300.0f, 0.0f},  // a straight ahead
        {570.0f, 15.0f}, // the bend begins 30 mm on: half a step of it
        {660.0f, 25.0f}, // in it, 30 degrees a step, held to the most
        {1000.0f, 0.0f}, // past it
        {1490.0f, 0.0f}, // past the record's end
    };
    for (const Row &r : rows) {
        char msg[24];
        snprintf(msg, sizeof msg, "at %.0f", static_cast<double>(r.along));
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.5f, r.steer, lineProfileSteerAhead(p, u, r.along), msg);
    }
    LineProfileUse off = u;
    off.steerLeadMm = 0.0f;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, lineProfileSteerAhead(p, off, 570.0f));

    // A corner, 30 degrees in the next 60 mm: turned at its rate; a gentler stretch is not one.
    u.tightDeg = 25.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 150.0f, lineProfileCornerRate(p, u, 660.0f, 300.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, lineProfileCornerRate(p, u, 570.0f, 300.0f)); // 15 degrees
    TEST_ASSERT_EQUAL_FLOAT(0.0f, lineProfileCornerRate(p, u, 300.0f, 300.0f));
}

static void test_a_sharp_corner_is_found_halfway_round_and_slowed_for_before_it()
{
    LineProfile p;
    p.count = 30;
    for (uint8_t i = 0; i < p.count; ++i) {
        p.heading[i] = static_cast<int8_t>(i <= 10 ? 0 : (i == 11 ? -30 : -42));
    }
    LineProfileUse u;
    u.turnDps = 150.0f;
    u.minMmS = 100.0f;
    u.decelMmS2 = 1000.0f;
    u.aheadMm = 600.0f;
    u.planDeg = 45.0f;
    u.planSpeedMmS = 300.0f;
    u.planBeforeMm = 200.0f;
    u.planAfterMm = 100.0f;
    u.planBrakeMm = 100.0f;
    LineCorner c;
    TEST_ASSERT_TRUE(lineProfileCornerAhead(p, u, 0.0f, c));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 642.0f, c.atMm); // -42 of -84, 0.7 of the way from 600 to 660
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -84.0f, c.turnDeg);
    TEST_ASSERT_FALSE(lineProfileCornerAhead(p, u, 760.0f, c)); // past its window
    u.planMaxDeg = 80.0f; // sharper than the arc is shaped for: the follower's
    TEST_ASSERT_FALSE(lineProfileCornerAhead(p, u, 0.0f, c));
    u.planMaxDeg = 110.0f;
    TEST_ASSERT_TRUE(lineProfileCornerAhead(p, u, 0.0f, c));
    // Down to the arc's speed 100 mm before it, held there through it, not to the steps' own.
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 700.0f, lineProfileSpeedCap(p, u, 342.0f, 700.0f));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 538.5f, lineProfileSpeedCap(p, u, 442.0f, 700.0f));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 300.0f, lineProfileSpeedCap(p, u, 620.0f, 700.0f));
    // Not planned: the steps' own (60 degrees in a step at 150 deg/s: 150 mm/s).
    u.planDeg = 0.0f;
    TEST_ASSERT_FALSE(lineProfileCornerAhead(p, u, 0.0f, c));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 150.0f, lineProfileSpeedCap(p, u, 620.0f, 700.0f));
}

int main(int, char **)
{
    UNITY_BEGIN();
    RUN_TEST(test_the_record_is_the_heading_every_step_from_the_start);
    RUN_TEST(test_the_speed_falls_for_a_bend_by_its_sharpness_and_rises_after);
    RUN_TEST(test_the_steering_leads_by_the_turn_ahead_in_the_record);
    RUN_TEST(test_a_sharp_corner_is_found_halfway_round_and_slowed_for_before_it);
    return UNITY_END();
}
