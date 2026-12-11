// ============================================================================
// motion/Heading.h  --  gyro bias and yaw integration. No hardware, no Arduino.h. The heading
// integrates a rate, so uncorrected bias accumulates (decisions/0008).
// docs/architecture/modules/heading.md
// ============================================================================

#pragma once

#include <math.h>
#include <stdint.h>

#include "spec/fixed/Hardware.h"
#include "spec/measurements/Robot.h"
#include "spec/tuning/Imu.h"

// The still gyro's offset, in raw counts. `spread` (standard deviation) shows a robot that was
// moved during the capture.
struct GyroBias {
    uint16_t samples = 0;
    float mean = 0.0f;   // running mean and sum of squared deviations (Welford),
    float m2 = 0.0f;     // which stay accurate where sum-of-squares would not
    float spread = 0.0f; // set by gyroBiasFinish()
    float counts = 0.0f;
    bool ready = false;
};

struct Heading {
    float deg = 0.0f; // 0 = the heading held when the bias was finished
};

inline void gyroBiasReset(GyroBias &bias)
{
    bias.samples = 0;
    bias.mean = 0.0f;
    bias.m2 = 0.0f;
    bias.spread = 0.0f;
    bias.counts = 0.0f;
    bias.ready = false;
}

// Held still. Saturates at GYRO_BIAS_SAMPLES so the sum cannot overflow.
inline void gyroBiasAccumulate(GyroBias &bias, int16_t yawRateCounts)
{
    if (bias.samples >= GYRO_BIAS_SAMPLES) {
        return;
    }
    ++bias.samples;
    const float x = static_cast<float>(yawRateCounts);
    const float delta = x - bias.mean;
    bias.mean += delta / static_cast<float>(bias.samples);
    bias.m2 += delta * (x - bias.mean);
}

// False if too few samples or too much scatter (robot moving). A perfectly steady rotation is
// not caught.
inline bool gyroBiasFinish(GyroBias &bias)
{
    bias.spread = 0.0f;
    if (bias.samples < GYRO_BIAS_MIN_SAMPLES) {
        bias.counts = 0.0f;
        bias.ready = false;
        return false;
    }
    bias.spread = sqrtf(bias.m2 / static_cast<float>(bias.samples));
    if (bias.spread > GYRO_BIAS_MAX_SPREAD_COUNTS) {
        bias.counts = 0.0f;
        bias.ready = false;
        return false;
    }
    bias.counts = bias.mean;
    bias.ready = true;
    return true;
}

// Into [-180, 180).
inline float headingWrapDeg(float deg)
{
    while (deg >= 180.0f) {
        deg -= 360.0f;
    }
    while (deg < -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

// Call the current direction `deg`.
inline void headingSet(Heading &heading, float deg)
{
    heading.deg = headingWrapDeg(deg);
}

inline float gyroYawRateDps(const GyroBias &bias, int16_t yawRateCounts)
{
    const float corrected = static_cast<float>(yawRateCounts) - bias.counts;
    const float dps = corrected / GYRO_COUNTS_PER_DPS;
    if constexpr (GYRO_YAW_INVERT) {
        return -dps;
    }
    return dps;
}

// CCW positive. Does nothing and returns 0 until the bias is ready.
inline float headingUpdate(Heading &heading, const GyroBias &bias, int16_t yawRateCounts,
                           uint16_t dtMs)
{
    if (!bias.ready) {
        return 0.0f;
    }
    const float dps = gyroYawRateDps(bias, yawRateCounts);
    heading.deg = headingWrapDeg(heading.deg + dps * (static_cast<float>(dtMs) / 1000.0f));
    return dps;
}
