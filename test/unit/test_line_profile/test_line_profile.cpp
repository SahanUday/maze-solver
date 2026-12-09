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
}

static void test_the_speed_falls_to_the_bend_speed_before_a_bend_and_rises_after()
{
    const LineProfile p = recorded(1500.0f);
    LineProfileUse u;
    u.bendDeg = 30.0f;
    u.windowMm = 120.0f;
    u.bendMmS = 300.0f;
    u.decelMmS2 = 1000.0f;
    u.aheadMm = 600.0f;
    struct Row {
        float along, cap;
    };
    // The first window turning 30 degrees begins at 540 mm (540 to 660).
    const Row rows[] = {
        {0.0f, 700.0f},                      // braking from 700 needs only 200 mm
        {400.0f, 608.3f},                    // 140 mm left: sqrt(300^2 + 2*1000*140)
        {560.0f, 300.0f},                    // in the bend
        {740.0f, 300.0f}, {1000.0f, 700.0f}, // out of it
    };
    for (const Row &r : rows) {
        char msg[24];
        snprintf(msg, sizeof msg, "at %.0f", static_cast<double>(r.along));
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1.0f, r.cap, lineProfileSpeedCap(p, u, r.along, 700.0f),
                                         msg);
    }
    // Not used, or nothing recorded: the speed as asked.
    LineProfileUse off = u;
    off.bendDeg = 0.0f;
    TEST_ASSERT_EQUAL_FLOAT(700.0f, lineProfileSpeedCap(p, off, 560.0f, 700.0f));
    TEST_ASSERT_EQUAL_FLOAT(700.0f, lineProfileSpeedCap(LineProfile{}, u, 560.0f, 700.0f));
}

int main(int, char **)
{
    UNITY_BEGIN();
    RUN_TEST(test_the_record_is_the_heading_every_step_from_the_start);
    RUN_TEST(test_the_speed_falls_to_the_bend_speed_before_a_bend_and_rises_after);
    return UNITY_END();
}
