// ============================================================================
//  test_tilt.cpp  --  inclineCounts(). No hardware needed.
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

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_the_slope_is_the_reading_less_the_level);
    RUN_TEST(test_only_the_forward_axis_counts);
    return UNITY_END();
}
