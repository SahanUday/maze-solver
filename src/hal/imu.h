// ============================================================================
// imu.h  --  MPU-6050 over I2C (Wire.h, ADR 0001).
// ============================================================================

#pragma once

#include "core/RobotState.h" // ImuRaw

// False if the sensor does not answer correctly. Blocks IMU_STARTUP_DELAY_MS; call once.
bool imuInit();

// Burst read, ~0.4 ms. False leaves `out` untouched. Not from an ISR.
bool imuRead(ImuRaw &out);
