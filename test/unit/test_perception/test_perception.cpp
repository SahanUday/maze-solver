// ============================================================================
//  test_perception.cpp  --  perceive(): RobotState in, distance / speed / yaw rate / walls /
//  incline / line view out. No hardware needed.
// ============================================================================

#include <initializer_list>
#include <unity.h>

#include "../../support/Calibration.h"

#include "sense/Perception.h"
#include "spec/fixed/Hardware.h"
#include "spec/measurements/Robot.h"

constexpr uint16_t DT_MS = 10;

static PerceiveParams params()
{
    PerceiveParams p;
    p.mmPerCount = 0.5f;
    p.dtMs = DT_MS;
    p.wall.sideMm = 200;
    p.wall.frontMm = 280;
    p.wall.centerDistMm = 120;
    p.irPitchMm = 10.0f;
    return p;
}

struct Rig {
    Perceiver pc;
    Perception out;
    PerceiveParams p = params();
    RobotState s;

    Rig()
    {
        perceiverReset(pc);
    }

    void tick()
    {
        perceive(pc, s, p, out);
    }
};

static void test_distance_is_the_mean_of_both_wheels_from_the_first_tick_on()
{
    Rig r;
    r.s.encoderCountL = 5000;
    r.s.encoderCountR = 5000;
    r.tick(); // only records the counts
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.out.motion.distMm);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.out.motion.speedMmS);
    r.s.encoderCountL += 100;
    r.s.encoderCountR += 300;
    r.tick();
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, r.out.motion.distMm); // 200 counts * 0.5 mm
    perceiverReset(r.pc);
    r.tick();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.out.motion.distMm);
}

static void test_speed_settles_at_the_true_speed()
{
    Rig r;
    r.tick();
    for (int i = 1; i <= 60; ++i) {
        r.s.encoderCountL = 2 * i; // 1 mm per tick = 100 mm/s
        r.s.encoderCountR = 2 * i;
        r.tick();
    }
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 100.0f, r.out.motion.speedMmS);
}

// The mission snaps the heading to the grid: the robot is not turning, so the rate is the gyro's.
static void test_heading_and_yaw_rate_are_passed_through()
{
    Rig r;
    r.s.headingDeg = 42.0f;
    r.s.yawRateDps = -17.5f;
    r.tick();
    TEST_ASSERT_EQUAL_FLOAT(42.0f, r.out.motion.headingDeg);
    TEST_ASSERT_EQUAL_FLOAT(-17.5f, r.out.motion.yawRateDps);
    r.s.headingDeg = 45.0f;
    r.tick();
    TEST_ASSERT_EQUAL_FLOAT(45.0f, r.out.motion.headingDeg);
    TEST_ASSERT_EQUAL_FLOAT(-17.5f, r.out.motion.yawRateDps);
}

static void test_the_walls_come_from_the_thresholds_and_the_echoes()
{
    Rig r;
    r.s.usValid = 0x07;
    r.s.distFrontMm = 100;
    r.s.distLeftMm = 90;
    r.s.distRightMm = 400;
    r.tick();
    TEST_ASSERT_TRUE(r.out.walls.front);
    TEST_ASSERT_TRUE(r.out.walls.left);
    TEST_ASSERT_FALSE(r.out.walls.right);

    Rig silent;
    silent.s.usValid = 0x03; // right has no echo: neither a wall nor open
    silent.s.distRightMm = 0;
    silent.tick();
    TEST_ASSERT_FALSE(silent.out.walls.rightValid);
    TEST_ASSERT_FALSE(silent.out.walls.right);
}

// Ticks that drive the robot on `mm` at 1 mm a tick (0.5 mm a count).
static void driveOn(Rig &r, int mm)
{
    for (int i = 0; i < mm; ++i) {
        r.s.encoderCountL += 2;
        r.s.encoderCountR += 2;
        r.tick();
    }
}

static void test_a_side_sensor_that_never_changes_while_driving_is_frozen()
{
    Rig r;
    r.s.usValid = 0x07;
    r.s.distLeftMm = 100;
    r.tick();
    for (int i = 0; i < static_cast<int>(SIDE_FROZEN_MM) + 2; ++i) {
        r.s.distRightMm = (i & 1) ? 110 : 112; // scatters, like a real reading
        driveOn(r, 1);
    }
    TEST_ASSERT_FALSE(r.out.walls.leftValid);
    TEST_ASSERT_FALSE(r.out.walls.left); // not a wall, and not "open" either
    TEST_ASSERT_TRUE(r.out.walls.rightValid);
    TEST_ASSERT_EQUAL_UINT16(0, r.out.sideBlindMs);
}

// Standing still beside a wall, one value is held for up to 460 ms at a time (the sensor's 4 mm
// steps), for seconds. It is a wall the whole time: the start check (#65) reads the tile's walls
// standing, after the countdown.
static void test_a_steady_side_reading_at_rest_is_not_frozen()
{
    Rig r;
    r.s.usValid = 0x07;
    r.s.distFrontMm = 700;
    r.s.distRightMm = 386;
    const struct {
        uint16_t mm;
        int ticks;
    } runs[] = {{128, 200}, {132, 46}, {128, 9}, {132, 9}, {128, 23}, {132, 300}};
    for (const auto &run : runs) {
        r.s.distLeftMm = run.mm;
        for (int i = 0; i < run.ticks; ++i) {
            r.tick();
            TEST_ASSERT_TRUE(r.out.walls.leftValid);
            TEST_ASSERT_TRUE(r.out.walls.left);
        }
    }
    TEST_ASSERT_TRUE(r.out.walls.rightValid); // the open side, as steady, is open
    TEST_ASSERT_FALSE(r.out.walls.right);
    TEST_ASSERT_EQUAL_UINT16(0, r.out.sideBlindMs);
}

// Standing still any value may repeat for ever, and a reading that scatters is never frozen.
static void test_a_steady_or_scattering_reading_is_not_frozen()
{
    Rig r;
    r.s.usValid = 0x07;
    r.s.distFrontMm = 117;
    for (int i = 0; i < 500; ++i) {
        r.s.distLeftMm = (i & 1) ? 100 : 103;
        r.s.distRightMm = (i & 1) ? 120 : 117;
        r.tick();
    }
    TEST_ASSERT_TRUE(r.out.walls.frontValid);
    TEST_ASSERT_TRUE(r.out.walls.leftValid);
    TEST_ASSERT_TRUE(r.out.walls.rightValid);
}

// One stray echo among agreeing neighbours is dropped; a real change comes through once two echoes
// agree on it.
static void test_a_stray_echo_is_not_passed_on()
{
    Rig r;
    r.s.usValid = 0x07;
    r.s.distFrontMm = 400;
    r.s.distRightMm = 120;
    uint16_t seen = 0;
    for (uint16_t mm : {117, 119, 118, 780, 117, 119, 118}) {
        r.s.distLeftMm = mm;
        r.tick();
        seen = r.out.walls.leftMm > seen ? r.out.walls.leftMm : seen;
        TEST_ASSERT_TRUE(r.out.walls.left);
    }
    TEST_ASSERT_TRUE(seen < 200);
}

static void test_a_real_change_passes_after_two_echoes()
{
    Rig r;
    r.s.usValid = 0x07;
    r.s.distFrontMm = 400;
    r.s.distRightMm = 120;
    for (uint16_t mm : {117, 119, 118, 117}) {
        r.s.distLeftMm = mm;
        r.tick();
    }
    r.s.distLeftMm = 402; // the wall ends
    r.tick();
    TEST_ASSERT_TRUE(r.out.walls.left); // one echo is not yet believed
    r.s.distLeftMm = 399;
    r.tick();
    TEST_ASSERT_FALSE(r.out.walls.left);
    TEST_ASSERT_TRUE(r.out.walls.leftMm >= 399);
}

static void test_a_front_reading_that_does_not_change_while_moving_is_frozen()
{
    Rig r;
    r.s.usValid = 0x07;
    r.s.distFrontMm = 300;
    r.tick();
    TEST_ASSERT_TRUE(r.out.walls.frontValid);
    for (int i = 1; i <= 100; ++i) { // 0.5 mm a count: 1 mm a tick
        r.s.encoderCountL = 2 * i;
        r.s.encoderCountR = 2 * i;
        r.tick();
    }
    TEST_ASSERT_FALSE(r.out.walls.frontValid);
    TEST_ASSERT_FALSE(r.out.walls.front);
    r.s.distFrontMm = 240; // the value moves: it is a sensor again
    r.tick();
    TEST_ASSERT_TRUE(r.out.walls.frontValid);
}

static void test_a_frozen_sensor_comes_back_when_the_value_moves()
{
    Rig r;
    r.s.usValid = 0x07;
    r.s.distLeftMm = 100;
    r.tick();
    driveOn(r, static_cast<int>(SIDE_FROZEN_MM) + 5);
    TEST_ASSERT_FALSE(r.out.walls.leftValid);
    r.s.distLeftMm = 103;
    r.tick();
    TEST_ASSERT_TRUE(r.out.walls.leftValid);
    TEST_ASSERT_TRUE(r.out.walls.left);
}

static void test_the_blind_time_counts_only_while_no_side_has_a_reading()
{
    Rig r;
    r.s.usValid = 0x01; // front only: both sides silent
    for (int i = 0; i < 25; ++i) {
        r.tick();
    }
    TEST_ASSERT_EQUAL_UINT16(25 * DT_MS, r.out.sideBlindMs);
    r.s.usValid = 0x03;
    r.s.distLeftMm = 100;
    r.tick();
    TEST_ASSERT_EQUAL_UINT16(0, r.out.sideBlindMs);
}

static void test_an_open_side_is_not_blind()
{
    // Far readings that arrive are valid: an opening is information, not a failure.
    Rig r;
    r.s.usValid = 0x07;
    for (int i = 0; i < 100; ++i) {
        r.s.distLeftMm = static_cast<uint16_t>(400 + (i & 3));
        r.s.distRightMm = static_cast<uint16_t>(405 + (i & 1));
        r.tick();
    }
    TEST_ASSERT_EQUAL_UINT16(0, r.out.sideBlindMs);
    TEST_ASSERT_TRUE(r.out.walls.leftValid);
    TEST_ASSERT_FALSE(r.out.walls.left);
}

static void test_the_incline_is_the_forward_axis_above_level()
{
    Rig r;
    r.s.imu.accel[IMU_ACCEL_AXIS_FORWARD] = IMU_ACCEL_FORWARD_LEVEL_COUNTS;
    r.tick();
    TEST_ASSERT_EQUAL_INT16(0, r.out.inclineCounts);
    r.s.imu.accel[IMU_ACCEL_AXIS_FORWARD] = static_cast<int16_t>(
        IMU_ACCEL_FORWARD_LEVEL_COUNTS + (IMU_ACCEL_NOSE_UP_NEGATIVE ? -2400 : 2400));
    r.tick();
    TEST_ASSERT_EQUAL_INT16(2400, r.out.inclineCounts);
}

static void test_a_captured_level_replaces_the_bench_value()
{
    Rig r;
    perceiverSetLevel(r.pc, 1000);
    r.s.imu.accel[IMU_ACCEL_AXIS_FORWARD] = 1000;
    r.tick();
    TEST_ASSERT_EQUAL_INT16(0, r.out.inclineCounts);
}

static void test_a_calibration_marks_its_usable_channels()
{
    Rig r;
    LineCalibration cal{};
    cal.scale[0] = 1;
    cal.scale[3] = 1;
    cal.scale[7] = 1;
    perceiverSetCalibration(r.pc, cal);
    TEST_ASSERT_EQUAL_HEX8(0b10001001, r.pc.usable);
}

// Calibrated on white 600 and black 1000 on every channel.
static void calibrate(Rig &r)
{
    perceiverSetCalibration(r.pc, calibrationFrom(600, 1000));
}

static void setAll(Rig &r, uint16_t counts)
{
    for (auto &c : r.s.irRaw) {
        c = counts;
    }
}

// Air is told from the raw counts, so it needs no calibration; nothing else is told without one.
static void test_without_a_calibration_only_air_is_told()
{
    Rig r;
    setAll(r, 900);
    r.tick();
    TEST_ASSERT_FALSE(r.out.line.valid);
    TEST_ASSERT_FALSE(r.out.line.allBlack);
    TEST_ASSERT_FALSE(r.out.line.allWhite);
    TEST_ASSERT_FALSE(r.out.line.onLine);
    setAll(r, 1020);
    r.tick();
    TEST_ASSERT_EQUAL(static_cast<int>(FloorClass::Air), static_cast<int>(r.out.floor));
}

static void test_the_floor_and_the_side_of_the_line_come_from_the_calibrated_array()
{
    Rig r;
    calibrate(r);
    const auto settle = [&r] {
        for (int i = 0; i < 4; ++i) {
            r.tick(); // the mask has hysteresis: it needs a few sweeps
        }
        return static_cast<int>(r.out.floor);
    };
    setAll(r, 1000);
    TEST_ASSERT_EQUAL(static_cast<int>(FloorClass::Black), settle());
    setAll(r, 600);
    TEST_ASSERT_EQUAL(static_cast<int>(FloorClass::White), settle());
    r.s.irRaw[0] = 1000; // D1, the robot's right end, on black
    TEST_ASSERT_EQUAL(static_cast<int>(FloorClass::Mixed), settle());
    TEST_ASSERT_TRUE(r.out.line.onLine);
    TEST_ASSERT_TRUE(r.out.line.errMm < 0.0f); // positive is left
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_distance_is_the_mean_of_both_wheels_from_the_first_tick_on);
    RUN_TEST(test_speed_settles_at_the_true_speed);
    RUN_TEST(test_heading_and_yaw_rate_are_passed_through);
    RUN_TEST(test_the_walls_come_from_the_thresholds_and_the_echoes);
    RUN_TEST(test_a_side_sensor_that_never_changes_while_driving_is_frozen);
    RUN_TEST(test_a_steady_side_reading_at_rest_is_not_frozen);
    RUN_TEST(test_a_steady_or_scattering_reading_is_not_frozen);
    RUN_TEST(test_a_stray_echo_is_not_passed_on);
    RUN_TEST(test_a_real_change_passes_after_two_echoes);
    RUN_TEST(test_a_front_reading_that_does_not_change_while_moving_is_frozen);
    RUN_TEST(test_a_frozen_sensor_comes_back_when_the_value_moves);
    RUN_TEST(test_the_blind_time_counts_only_while_no_side_has_a_reading);
    RUN_TEST(test_an_open_side_is_not_blind);
    RUN_TEST(test_the_incline_is_the_forward_axis_above_level);
    RUN_TEST(test_a_captured_level_replaces_the_bench_value);
    RUN_TEST(test_a_calibration_marks_its_usable_channels);
    RUN_TEST(test_without_a_calibration_only_air_is_told);
    RUN_TEST(test_the_floor_and_the_side_of_the_line_come_from_the_calibrated_array);
    return UNITY_END();
}
