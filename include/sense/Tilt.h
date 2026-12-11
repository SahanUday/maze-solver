// ============================================================================
//  sense/Tilt.h  --  nose-up slope from the accelerometer's forward axis, in counts. No hardware,
//  no Arduino.h - testable under env:native.
//
//  Gravity on the forward axis is IMU_ACCEL_ONE_G_COUNTS * sin(incline), so a threshold in counts
//  answers "on the bridge" without trigonometry (decisions/0008). Valid at constant speed or at
//  rest only: the robot's own acceleration reads as a slope (500 mm/s^2 is about 875 counts).
//  docs/architecture/modules/perception.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/measurements/Robot.h"
#include "spec/tuning/Imu.h"
#include "core/RobotState.h"

static_assert(IMU_ACCEL_AXIS_FORWARD < 3, "IMU_ACCEL_AXIS_FORWARD indexes ImuRaw::accel");

// Slope in accel counts, positive = nose up, against `levelCounts` (the forward-axis reading on
// level ground). Saturates at +-INT16_MAX.
inline int16_t inclineCounts(const ImuRaw &imu, int16_t levelCounts)
{
    int32_t slope = static_cast<int32_t>(imu.accel[IMU_ACCEL_AXIS_FORWARD]) - levelCounts;
    if constexpr (IMU_ACCEL_NOSE_UP_NEGATIVE) {
        slope = -slope;
    }
    if (slope > INT16_MAX) {
        return INT16_MAX;
    }
    return static_cast<int16_t>(slope < -INT16_MAX ? -INT16_MAX : slope);
}
