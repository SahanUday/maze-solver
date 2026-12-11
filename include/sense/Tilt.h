// ============================================================================
// sense/Tilt.h  --  nose-up slope from the forward accelerometer axis, in counts (no
// trigonometry, decisions/0008). Valid at rest or constant speed only: 500 mm/s^2 reads as about
// 875 counts. No hardware, no Arduino.h.
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/measurements/Robot.h"
#include "spec/tuning/Imu.h"
#include "core/RobotState.h"

static_assert(IMU_ACCEL_AXIS_FORWARD < 3, "IMU_ACCEL_AXIS_FORWARD indexes ImuRaw::accel");

// Positive = nose up, against the level reading. Saturates.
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
