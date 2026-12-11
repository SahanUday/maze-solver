// ============================================================================
// operator_io.h  --  the panel's pins: start button, DIP bank, two LEDs. The logic is
// include/panel/.
// ============================================================================

#pragma once

#include <stdint.h>

#include "panel/PanelLeds.h"

void operatorIoInit();

// Bit i is set while PIN_DIP[i] is ON.
uint8_t operatorIoDip();

bool operatorIoStartButton();

void operatorIoTick(uint32_t nowMs, const PanelView &view);
