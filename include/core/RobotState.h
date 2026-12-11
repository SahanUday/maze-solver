// ============================================================================
// core/RobotState.h  --  the boundary between drivers and algorithms: drivers write it once per
// tick, algorithm code only reads it.
// ============================================================================

#pragma once

#include <stdint.h>

// One MPU-6050 burst read, in the sensor's own axes and counts.
struct ImuRaw {
    int16_t accel[3] = {0, 0, 0}; // X, Y, Z
    int16_t temp = 0;             // chip temperature, for bias-drift diagnostics
    int16_t gyro[3] = {0, 0, 0};  // X, Y, Z; index IMU_GYRO_AXIS_YAW is the yaw rate
};

struct RobotState {
    // ---- Timing ------------------------------------------------------
    uint32_t timestampMs = 0; // millis() at the start of this tick

    // ---- Odometry (from the encoder driver) ---------------------------
    int32_t encoderCountL = 0; // signed 4x counts since boot, + = wheel-forward
    int32_t encoderCountR = 0;

    // ---- Orientation (from the gyro driver) ---------------------------
    float headingDeg = 0.0f; // fused/integrated yaw, 0 = start heading
    float yawRateDps = 0.0f; // bias-corrected yaw rate, deg/s, + = CCW; the rate headingDeg used

    // The MPU-6050's 0x3B..0x48 block, raw (decisions/0008).
    ImuRaw imu;

    // Meaningful only when the usValid bit is set. Mounting offsets included.
    uint16_t distFrontMm = 0;
    uint16_t distLeftMm = 0;
    uint16_t distRightMm = 0;

    // Bit 0 front, 1 left, 2 right. Clear = no echo, not an empty corridor.
    uint8_t usValid = 0;
    static constexpr uint8_t kUsFront = 1u << 0;
    static constexpr uint8_t kUsLeft = 1u << 1;
    static constexpr uint8_t kUsRight = 1u << 2;

    // Raw ADC counts, index 0 = D1. Lower = white; ~1020 = nothing in range.
    uint16_t irRaw[8] = {0, 0, 0, 0, 0, 0, 0, 0};
};
