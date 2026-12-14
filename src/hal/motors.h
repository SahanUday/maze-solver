// ============================================================================
// motors.h  --  two BTS7960 drivers, register-level PWM.
// ============================================================================

#pragma once

#include <stdint.h>

enum class Motor : uint8_t { Left, Right };

// All low, EN low (coast), timers at duty 0. Does not enable.
void motorsInit();

// false = coast, and both commands zeroed.
void motorsEnable(bool enabled);

// Signed counts, clamped to +-MOTOR_PWM_TOP; > 0 is forward.
void motorSet(Motor motor, int16_t command);
