// ============================================================================
// core/MathUtil.h  --  small arithmetic helpers. No hardware, no Arduino.h.
// ============================================================================

#pragma once

#include <stdint.h>

inline float absf(float x)
{
    return x < 0.0f ? -x : x;
}

inline float clampSymmetric(float x, float limit)
{
    return x > limit ? limit : (x < -limit ? -limit : x);
}

// Saturating add, for time counters.
inline uint16_t satAddU16(uint16_t a, uint16_t b)
{
    return a > UINT16_MAX - b ? UINT16_MAX : static_cast<uint16_t>(a + b);
}
