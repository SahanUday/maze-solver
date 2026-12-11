// ============================================================================
// spec/tuning/Imu.h  --  gyro bias capture and the ramp threshold. Chip settings:
// fixed/Hardware.h; orientation: measurements/Robot.h.
// ============================================================================

#pragma once

#include <stdint.h>
#include "spec/measurements/Robot.h"

// ---- Gyro bias capture ------------------------------------------ [TUNED] --
// At boot, robot still. A 2 deg/s bias would grow to ~960 deg in 8 minutes.
constexpr uint16_t GYRO_BIAS_SAMPLES = 1000;
constexpr uint16_t GYRO_BIAS_MIN_SAMPLES = 500; // fewer usable reads = not trustworthy
// A noisier capture is repeated. Still: 1.9-2.9 counts; being turned: 334 (2026-10-14).
constexpr float GYRO_BIAS_MAX_SPREAD_COUNTS = 8.0f;
constexpr uint8_t GYRO_BIAS_MAX_ATTEMPTS = 10; // each is ~1.4 s at boot
static_assert(GYRO_BIAS_MAX_ATTEMPTS >= 1, "at least one capture attempt");
// Drift after the capture: 2.4 to 4.8 deg in 10 minutes (2026-10-14, docs/calibration/).

// ---- Ramp incline ------------------------------------------ [HOST MODEL] --
// Above this slope all white is not a lost line. 6 deg: flat reads ~0.8, the ramp ~12.
constexpr int16_t RAMP_INCLINE_COUNTS =
    static_cast<int16_t>(static_cast<int32_t>(IMU_ACCEL_ONE_G_COUNTS) * 1045 / 10000);
