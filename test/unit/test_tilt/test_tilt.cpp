// ============================================================================
//  test_tilt.cpp  --  inclineCounts() and the level capture. No hardware needed.
// ============================================================================

#include <math.h>
#include <unity.h>

#include "sense/Tilt.h"
#include "spec/measurements/Robot.h"
#include "spec/tuning/Imu.h"

constexpr int16_t LEVEL = IMU_ACCEL_FORWARD_LEVEL_COUNTS;

// A reading with the forward axis `slope` counts nose-up from level (negative = nose down).
static ImuRaw noseUp(int16_t slope, int16_t level = LEVEL)
{
    ImuRaw r;
    r.accel[IMU_ACCEL_AXIS_FORWARD] =
        static_cast<int16_t>(IMU_ACCEL_NOSE_UP_NEGATIVE ? level - slope : level + slope);
    return r;
}

// The slope is the forward axis less its level reading, nose up positive, saturating at int16.
static void test_the_slope_is_the_reading_less_the_level()
{
    const int16_t flipped = IMU_ACCEL_NOSE_UP_NEGATIVE ? 155 : -155;
    struct Row {
        int16_t slope;
        int16_t takenAt;
        int16_t want;
    };
    const Row rows[] = {
        {0, LEVEL, 0},
        {2387, LEVEL, 2387},
        {-2387, LEVEL, -2387},
        {3000, static_cast<int16_t>(LEVEL + 155), static_cast<int16_t>(3000 + flipped)},
    };
    for (const Row &row : rows) {
        TEST_ASSERT_EQUAL_INT16(row.want, inclineCounts(noseUp(row.slope), row.takenAt));
    }
    ImuRaw r;
    r.accel[IMU_ACCEL_AXIS_FORWARD] = IMU_ACCEL_NOSE_UP_NEGATIVE ? INT16_MIN : INT16_MAX;
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, inclineCounts(r, IMU_ACCEL_NOSE_UP_NEGATIVE ? 245 : -245));
}

static void test_only_the_forward_axis_counts()
{
    ImuRaw r = noseUp(3000);
    for (int axis = 0; axis < 3; ++axis) {
        if (axis != IMU_ACCEL_AXIS_FORWARD) {
            r.accel[axis] = 12000; // a sideways lean or a changed Z must not read as slope
        }
    }
    TEST_ASSERT_EQUAL_INT16(3000, inclineCounts(r, LEVEL));
}

static void feed(InclineLevel &l, int16_t value, int n)
{
    ImuRaw r;
    r.accel[IMU_ACCEL_AXIS_FORWARD] = value;
    for (int i = 0; i < n; ++i) {
        inclineLevelAccumulate(l, r);
    }
}

// The level is the average of a still capture. Too few samples, or too wide a range, keeps the
// built-in level.
static void test_a_level_capture_is_averaged_or_refused()
{
    constexpr int16_t RANGE = INCLINE_LEVEL_MAX_RANGE_COUNTS;
    struct Row {
        int16_t first;
        int firstN;
        int16_t second;
        int secondN;
        bool ok;
        int16_t level;
        const char *why;
    };
    const Row rows[] = {
        {300, 60, 340, 60, true, 320, "averaged"},
        {-400, 100, -400, 0, true, -400, "negative"},
        {0, 60, RANGE, 60, true, RANGE / 2, "at the range limit"},
        {0, 60, RANGE + 1, 60, false, LEVEL, "moving"},
        {900, INCLINE_LEVEL_MIN_SAMPLES - 1, 900, 0, false, LEVEL, "too few"},
        {100, 70000, 100, 0, true, 100, "an overrun capture does not overflow"},
    };
    for (const Row &row : rows) {
        InclineLevel l;
        feed(l, row.first, row.firstN);
        feed(l, row.second, row.secondN);
        TEST_ASSERT_EQUAL_MESSAGE(row.ok, inclineLevelFinish(l), row.why);
        TEST_ASSERT_EQUAL_MESSAGE(row.ok, l.ready, row.why);
        TEST_ASSERT_EQUAL_INT16_MESSAGE(row.level, l.counts, row.why);
    }
}

static void test_reset_forgets_the_capture()
{
    InclineLevel l;
    feed(l, 500, 100);
    inclineLevelFinish(l);
    inclineLevelReset(l);
    TEST_ASSERT_FALSE(l.ready);
    TEST_ASSERT_EQUAL_UINT16(0, l.samples);
    TEST_ASSERT_EQUAL_INT16(IMU_ACCEL_FORWARD_LEVEL_COUNTS, l.counts);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_the_slope_is_the_reading_less_the_level);
    RUN_TEST(test_only_the_forward_axis_counts);
    RUN_TEST(test_a_level_capture_is_averaged_or_refused);
    RUN_TEST(test_reset_forgets_the_capture);
    return UNITY_END();
}
