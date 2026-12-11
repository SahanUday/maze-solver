// ============================================================================
// encoders.h  --  quadrature encoder HAL (register-level, 4x).
// ============================================================================

#pragma once

#include <stdint.h>

void encodersInit();

// Atomic snapshot of both counts; + is wheel-forward.
void encodersRead(int32_t &left, int32_t &right);
