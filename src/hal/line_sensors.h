// ============================================================================
// line_sensors.h  --  8-channel analog IR array driver.
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/fixed/Hardware.h"

// Takes the ADC and PORTF and turns the emitters on. Call once.
void lineSensorsInit();

// 10-bit counts, index 0 = D1, lower = more reflection. Blocks ~240 us.
void lineSensorsRead(uint16_t (&counts)[IR_CHANNEL_COUNT]);
