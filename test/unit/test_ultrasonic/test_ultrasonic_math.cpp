// ============================================================================
//  test_ultrasonic_math.cpp  --  UltrasonicMath.h against synthetic echo
//  durations. No hardware: the input is a tick count.
// ============================================================================

#include <initializer_list>
#include <unity.h>

#include "sense/UltrasonicMath.h"
#include "spec/fixed/Hardware.h"

// mm = ticks * 343 / 4000, truncated, then the mounting offset. An invalid reading carries 0, so a
// caller that ignores `valid` reads nothing plausible, least of all "clear to the full range".
static void test_ticks_and_offset_to_a_reading()
{
    struct Row {
        uint16_t ticks;
        int16_t offset;
        bool valid;
        uint16_t mm;
        const char *why;
    };
    const Row rows[] = {
        {0, 0, false, 0, "no echo"},
        {100, 0, false, 0, "inside the dead zone"},
        {100, 50, false, 0, "an offset does not rescue the dead zone"},
        {4000, 0, true, 343, "exact"},
        {2740, 0, true, 234, "truncated"},
        {26239, 0, true, 2249, "the arena's longest sight line"},
        {4000, 20, true, 363, "offset out"},
        {4000, -20, true, 323, "offset in"},
        {4000, -400, false, 0, "an offset past zero does not wrap"},
        {US_ECHO_TIMEOUT_TICKS + 1, 0, false, 0, "past the deadline"},
        {US_ECHO_TIMEOUT_TICKS + 1, -2000, false, 0, "an offset does not move the deadline"},
        {60000, 0, false, 0, "long past it"},
    };
    for (const Row &row : rows) {
        const UltrasonicReading r = ultrasonicReadingFromTicks(row.ticks, row.offset);
        TEST_ASSERT_EQUAL_MESSAGE(row.valid, r.valid, row.why);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(row.mm, r.distanceMm, row.why);
    }
}

// The widest products: ticks * 343 needs 32 bits, and a large offset must not wrap.
static void test_no_overflow_at_the_deadline()
{
    for (const int16_t offset : {int16_t{0}, int16_t{30000}}) {
        const UltrasonicReading r = ultrasonicReadingFromTicks(US_ECHO_TIMEOUT_TICKS, offset);
        TEST_ASSERT_TRUE(r.valid);
        TEST_ASSERT_UINT16_WITHIN(5, US_RANGE_CAP_MM + offset, r.distanceMm);
    }
}

// Unity links against these unconditionally.
extern "C" void setUp(void) {}
extern "C" void tearDown(void) {}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_ticks_and_offset_to_a_reading);
    RUN_TEST(test_no_overflow_at_the_deadline);
    return UNITY_END();
}
