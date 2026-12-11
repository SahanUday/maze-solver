// ============================================================================
// spec/measurements/Robot.h  --  the robot as built. Re-measure after a chassis change.
// ============================================================================

#pragma once

#include <stdint.h>
#include "spec/fixed/Hardware.h"

// ---- Drivetrain polarity ------------------------------------- [MEASURED] --
// Forward command: the robot rolls forward and the count rises.
constexpr bool MOTOR_L_INVERT = true;
constexpr bool MOTOR_R_INVERT = false;
constexpr bool ENC_L_INVERT = false;
constexpr bool ENC_R_INVERT = true;
// Checked 2026-11-30 on the PCB, wheels lifted. The PCB lands the right encoder's A and B
// swapped (decisions/0029).

// ---- Wheel / drivetrain geometry ----------------------------- [MEASURED] --
constexpr uint16_t WHEEL_DIAMETER_MM = 65; // ruler, rolled circumference / pi
// A 109 deg gyro pivot against the encoders; includes tyre scrub (tyre spacing ~155 mm).
constexpr uint16_t TRACK_WIDTH_MM = 170;
constexpr uint16_t ENCODER_COUNTS_PER_REV = 898; // 10 hand turns: left 8978, right 8971
constexpr float MM_PER_ENCODER_COUNT =
    3.14159265f * WHEEL_DIAMETER_MM / ENCODER_COUNTS_PER_REV; // ~0.2274

// ---- IR array mounting --------------------------------------- [MEASURED] --
// Sensor face to floor.
constexpr float IR_RIDE_HEIGHT_MM = 7.0f;
constexpr float IR_SENSOR_PITCH_MM = 8.0f;          // channel to channel
constexpr float IR_ARRAY_FORWARD_OFFSET_MM = 86.0f; // wheel axle to the array's sensing line
// D1 (A0) is the robot's RIGHT end (black card test).
constexpr bool IR_D1_ON_RIGHT = true;

// ---- Ultrasonic offsets -------------------------------------- [MEASURED] --
// offset = true distance - raw reading. Front is from the wheel axle, sides from the centreline.
// Front: walls at 150-300 mm gave +83..+86 mm (2026-10-14).
constexpr int16_t US_OFFSET_FRONT_MM = 84;
// Sides: set 2026-11-30 so that both read right in a 255 mm corridor with the robot centred
// (the error varies 0 to 11 mm across the corridor).
constexpr int16_t US_OFFSET_LEFT_MM = 40;
constexpr int16_t US_OFFSET_RIGHT_MM = 56;

// ---- Side ultrasonic position -------------------------------------- [MEASURED] --
// Ahead of the wheel axle, from the CAD
// (docs/calibration/2026-11-30-side-sonars-and-the-maze.md).
constexpr float US_SIDE_FORWARD_MM = 50.0f;

// ---- Ultrasonic range ------------------------------------------- [DESIGN] --
// Datasheet, not checked on the robot.
constexpr uint16_t US_MIN_RANGE_MM = 20;
constexpr uint16_t US_MAX_RANGE_MM = 4000;

// ---- IMU mounting and polarity ------------------------------- [MEASURED] --
constexpr uint8_t IMU_GYRO_AXIS_YAW = 2; // board mounted flat, so yaw is Z
// A counter-clockwise turn must raise headingDeg (checked 2026-10-13).
constexpr bool GYRO_YAW_INVERT = false;

// The accel axis along the robot, read by the incline test (decisions/0008). Lifting the nose
// (2026-10-13) showed +Y points to the rear.
constexpr uint8_t IMU_ACCEL_AXIS_FORWARD = 1;     // index into ImuRaw::accel (0 X, 1 Y, 2 Z)
constexpr bool IMU_ACCEL_NOSE_UP_NEGATIVE = true; // that axis reads negative when the nose is up
// |g| on this unit (4.7% above ACCEL_COUNTS_PER_G): use this in angle formulas. Level readings
// vary with the surface, so the incline test takes its own level at start.
constexpr uint16_t IMU_ACCEL_ONE_G_COUNTS = 17152;
constexpr int16_t IMU_ACCEL_FORWARD_LEVEL_COUNTS = 245; // forward-axis (Y) reading when level
// 32-bit: 16384 * 11 does not fit the Mega's int.
static_assert(static_cast<uint32_t>(IMU_ACCEL_ONE_G_COUNTS) * 10 >
                      static_cast<uint32_t>(ACCEL_COUNTS_PER_G) * 9 &&
                  static_cast<uint32_t>(IMU_ACCEL_ONE_G_COUNTS) * 10 <
                      static_cast<uint32_t>(ACCEL_COUNTS_PER_G) * 11,
              "measured 1 g should be within 10% of the nominal scale");
