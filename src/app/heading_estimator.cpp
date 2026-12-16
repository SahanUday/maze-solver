#include "app/heading_estimator.h"

#include <Arduino.h>

#include "hal/imu.h"
#include "motion/Heading.h"
#include "spec/fixed/Hardware.h"
#include "spec/measurements/Robot.h"
#include "spec/tuning/Imu.h"

namespace
{

// The IMU can be absent (unplugged); the loop runs without it.
bool g_imuPresent = false;
GyroBias g_gyroBias;
Heading g_heading;

// Average the yaw rate with the robot still. Blocking, ~1.4 s per attempt, 1 ms
// between reads so samples are independent. A scattered capture is repeated; false if all fail.
bool calibrateGyroBias()
{
    for (uint8_t attempt = 1; attempt <= GYRO_BIAS_MAX_ATTEMPTS; ++attempt) {
        GyroBias capture;
        gyroBiasReset(capture);
        for (uint16_t i = 0; i < GYRO_BIAS_SAMPLES; ++i) {
            ImuRaw sample;
            if (imuRead(sample)) {
                gyroBiasAccumulate(capture, sample.gyro[IMU_GYRO_AXIS_YAW]);
            }
            delay(1);
        }
        if (gyroBiasFinish(capture)) {
            g_gyroBias = capture;
            return true;
        }
    }
    return false;
}

} // namespace

bool headingEstimatorInit()
{
    g_imuPresent = imuInit();
    if (g_imuPresent) {
        // Hold the robot still through this. If every capture fails the heading stays at 0.
        calibrateGyroBias();
    }
    return g_imuPresent;
}

void headingEstimatorRead(RobotState &state)
{
    // A failed transfer keeps the last sample and skips the integration.
    if (g_imuPresent && imuRead(state.imu)) {
        state.yawRateDps = headingUpdate(g_heading, g_gyroBias, state.imu.gyro[IMU_GYRO_AXIS_YAW],
                                         CONTROL_LOOP_PERIOD_MS);
    }
    state.headingDeg = g_heading.deg;
}

void headingEstimatorApplyFix(float fixDeg)
{
    headingSet(g_heading, g_heading.deg - fixDeg);
}

bool headingEstimatorRezero()
{
    if (!g_imuPresent || !calibrateGyroBias()) {
        return false;
    }
    headingSet(g_heading, 0.0f);
    return true;
}
