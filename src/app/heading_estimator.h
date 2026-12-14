// ============================================================================
// heading_estimator.h  --  the gyro heading: IMU, boot bias capture and yaw integration into
// RobotState. The arithmetic is motion/Heading.h. docs/architecture/modules/heading.md
// ============================================================================

#pragma once

#include "core/RobotState.h"

// Starts the IMU and captures the bias, robot still (blocking). False if no IMU.
bool headingEstimatorInit();

void headingEstimatorRead(RobotState &state);

void headingEstimatorApplyFix(float fixDeg);

// Capture the bias again and zero the heading (blocking; for the bench). On failure the old
// values stay.
bool headingEstimatorRezero();
