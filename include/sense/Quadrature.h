// ============================================================================
// sense/Quadrature.h  --  4x quadrature decoding. State is (B << 1) | A; +1 means A leads B
// (00 -> 01 -> 11 -> 10 -> 00). No hardware, no Arduino.h.
// ============================================================================

#pragma once

#include <stdint.h>

constexpr uint8_t quadraturePosition(uint8_t state)
{
    return static_cast<uint8_t>((state ^ (state >> 1)) & 3); // & 3 : keeps only the lowest two bits
}

// A two-state jump (missed edge or noise) has no direction, so it counts 0.
constexpr int8_t quadratureDelta(uint8_t prevState, uint8_t currState)
{
    const uint8_t d =
        static_cast<uint8_t>((quadraturePosition(currState) - quadraturePosition(prevState)) & 3);
    return (d & 1) ? static_cast<int8_t>(2 - d) : static_cast<int8_t>(0);
}
