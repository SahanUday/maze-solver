// ============================================================================
//  test_heading.cpp  --  gyro bias averaging and yaw integration. No hardware.
//  The fixtures are synthetic: no real sensor has been read yet, so these test
//  the arithmetic and its guards, not any measured behaviour.
// ============================================================================

#include <unity.h>

#include "motion/Heading.h"
#include "spec/fixed/Hardware.h"
#include "spec/measurements/Robot.h"
#include "spec/tuning/Imu.h"

// A bias calibration of `samples` readings, each `counts`.
static GyroBias calibrated(int16_t counts, uint16_t samples)
{
    GyroBias bias;
    gyroBiasReset(bias);
    for (uint16_t i = 0; i < samples; ++i) {
        gyroBiasAccumulate(bias, counts);
    }
    gyroBiasFinish(bias);
    return bias;
}

// A capture of `samples` readings alternating `centre` +- `half`: mean `centre`, standard deviation
// `half`. Stands in for a still gyro (small `half`) or one that was being moved (large `half`).
static GyroBias scattered(int16_t centre, int16_t half, uint16_t samples)
{
    GyroBias bias;
    gyroBiasReset(bias);
    for (uint16_t i = 0; i < samples; ++i) {
        gyroBiasAccumulate(bias, static_cast<int16_t>(centre + ((i & 1) ? half : -half)));
    }
    const bool finished = gyroBiasFinish(bias);
    TEST_ASSERT_EQUAL(bias.ready, finished);
    return bias;
}

static void test_reset_leaves_nothing_sampled_and_not_ready()
{
    GyroBias bias;
    gyroBiasAccumulate(bias, 123);
    gyroBiasReset(bias);
    TEST_ASSERT_EQUAL_UINT16(0, bias.samples);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, bias.mean);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, bias.m2);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, bias.spread);
    TEST_ASSERT_FALSE(bias.ready);
}

// What a capture of readings `centre` +- `half` gives. It is refused with too few samples, or with
// a scatter that says the robot was moving (a hand turn reads ~1600 counts and varies a lot). A
// turn at a perfectly steady rate cannot be told from a still gyro with a large zero.
static void test_a_capture_gives_the_zero_or_is_refused()
{
    constexpr int16_t UNDER = static_cast<int16_t>(GYRO_BIAS_MAX_SPREAD_COUNTS) - 1;
    struct Row {
        int16_t centre;
        int16_t half;
        uint16_t samples;
        bool ready;
        const char *why;
    };
    const Row rows[] = {
        {40, 0, GYRO_BIAS_SAMPLES, true, "steady"},
        {-37, 0, GYRO_BIAS_SAMPLES, true, "negative"},
        {15, 3, GYRO_BIAS_SAMPLES, true, "a still robot's noise"},
        {15, UNDER, GYRO_BIAS_SAMPLES, true, "just under the spread limit"},
        {15, UNDER + 2, GYRO_BIAS_SAMPLES, false, "just over it"},
        {1600, 330, GYRO_BIAS_SAMPLES, false, "turned by hand"},
        {1600, 0, GYRO_BIAS_SAMPLES, true, "a steady turn is not caught"},
        {40, 0, GYRO_BIAS_MIN_SAMPLES, true, "just enough samples"},
        {40, 0, GYRO_BIAS_MIN_SAMPLES - 1, false, "too few"},
    };
    for (const Row &row : rows) {
        const GyroBias bias = scattered(row.centre, row.half, row.samples);
        TEST_ASSERT_EQUAL_MESSAGE(row.ready, bias.ready, row.why);
        // An odd count leaves the +- unpaired by half / samples.
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.1f, row.ready ? row.centre : 0.0f, bias.counts, row.why);
        if (row.samples == GYRO_BIAS_SAMPLES) {
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.5f, row.half, bias.spread, row.why);
        }
    }
}

static void test_the_average_is_not_the_integer_division()
{
    GyroBias bias;
    gyroBiasReset(bias);
    // An odd number of samples, one more 1 than 0: the mean is just over a half count.
    const uint16_t n = GYRO_BIAS_MIN_SAMPLES | 1u;
    for (uint16_t i = 0; i < n; ++i) {
        gyroBiasAccumulate(bias, i <= n / 2 ? 1 : 0);
    }
    TEST_ASSERT_TRUE(gyroBiasFinish(bias));
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, static_cast<float>(n / 2 + 1) / n, bias.counts);
}

static void test_accumulating_past_the_limit_is_ignored_not_overflowed()
{
    GyroBias bias;
    gyroBiasReset(bias);
    for (uint32_t i = 0; i < GYRO_BIAS_SAMPLES * 3UL; ++i) {
        gyroBiasAccumulate(bias, 32767);
    }
    TEST_ASSERT_EQUAL_UINT16(GYRO_BIAS_SAMPLES, bias.samples);
    TEST_ASSERT_TRUE(gyroBiasFinish(bias));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 32767.0f, bias.counts);
}

static void test_a_rejected_capture_can_be_redone_after_a_reset()
{
    GyroBias bias = scattered(1600, 330, GYRO_BIAS_SAMPLES);
    TEST_ASSERT_FALSE(bias.ready);
    gyroBiasReset(bias);
    for (uint16_t i = 0; i < GYRO_BIAS_SAMPLES; ++i) {
        gyroBiasAccumulate(bias, static_cast<int16_t>(15 + ((i & 1) ? 2 : -2)));
    }
    TEST_ASSERT_TRUE(gyroBiasFinish(bias));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.0f, bias.counts); // nothing left over from the first try
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f, bias.spread);
}

// Rate = (reading - zero) in deg/s; the heading is its integral, kept in [-180, 180).
static void test_the_heading_integrates_the_rate_less_the_zero()
{
    struct Row {
        int16_t zero;
        float dps;
        float deg; // after 1 s
        const char *why;
    };
    const float s = GYRO_YAW_INVERT ? -1.0f : 1.0f;
    const Row rows[] = {
        {250, 0.0f, 0.0f, "a still robot does not drift whatever its zero"},
        {100, 90.0f, 90.0f * s, "a steady turn"},
        {0, 180.0f, -180.0f, "half a turn wraps"},
    };
    for (const Row &row : rows) {
        const GyroBias bias = calibrated(row.zero, GYRO_BIAS_SAMPLES);
        const int16_t counts = static_cast<int16_t>(row.zero + row.dps * GYRO_COUNTS_PER_DPS);
        Heading heading;
        float dps = 0.0f;
        for (uint16_t tick = 0; tick < 100; ++tick) {
            dps = headingUpdate(heading, bias, counts, CONTROL_LOOP_PERIOD_MS);
        }
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.01f, row.dps * s, dps, row.why);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.5f, row.deg, heading.deg, row.why);
    }
}

static void test_nothing_integrates_before_the_zero_is_ready()
{
    GyroBias bias;
    gyroBiasReset(bias);
    Heading heading;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, headingUpdate(heading, bias, 20000, CONTROL_LOOP_PERIOD_MS));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, heading.deg);
}

static void test_angles_wrap_into_minus_180_to_180()
{
    const float rows[][2] = {{360.0f, 0.0f},    {190.0f, -170.0f},  {-190.0f, 170.0f},
                             {180.0f, -180.0f}, {-180.0f, -180.0f}, {179.0f, 179.0f},
                             {270.0f, -90.0f}};
    for (const auto &row : rows) {
        TEST_ASSERT_EQUAL_FLOAT(row[1], headingWrapDeg(row[0]));
        Heading heading;
        headingSet(heading, row[0]);
        TEST_ASSERT_EQUAL_FLOAT(row[1], heading.deg);
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_reset_leaves_nothing_sampled_and_not_ready);
    RUN_TEST(test_a_capture_gives_the_zero_or_is_refused);
    RUN_TEST(test_the_average_is_not_the_integer_division);
    RUN_TEST(test_accumulating_past_the_limit_is_ignored_not_overflowed);
    RUN_TEST(test_a_rejected_capture_can_be_redone_after_a_reset);
    RUN_TEST(test_the_heading_integrates_the_rate_less_the_zero);
    RUN_TEST(test_nothing_integrates_before_the_zero_is_ready);
    RUN_TEST(test_angles_wrap_into_minus_180_to_180);
    return UNITY_END();
}
