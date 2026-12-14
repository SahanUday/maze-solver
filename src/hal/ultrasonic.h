// ============================================================================
// ultrasonic.h  --  3x HC-SR04 ranging, non-blocking.
// ============================================================================

#pragma once

#include <stdint.h>

enum class Ultrasonic : uint8_t { Front = 0, Left = 1, Right = 2 };

void ultrasonicInit();

// Advance the round-robin, once per tick. Never blocks.
void ultrasonicUpdate();

// Check ultrasonicValidMask() first.
uint16_t ultrasonicDistanceMm(Ultrasonic sensor);

// Bit per sensor, same order as the enum.
uint8_t ultrasonicValidMask();
