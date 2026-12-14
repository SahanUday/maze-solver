// ============================================================================
// spec/tuning/Panel.h  --  operator panel timings.
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Start ------------------------------------------------------- [TUNED] --
// Time to take the hands off.
constexpr uint16_t PANEL_START_DELAY_MS = 1000;
// Debounce.
constexpr uint8_t PANEL_START_DEBOUNCE_TICKS = 5;

// ---- LED patterns ------------------------------------------------ [DESIGN] --
constexpr uint16_t PANEL_HEARTBEAT_HALF_PERIOD_MS = 500;  // on, then off, this long each
constexpr uint16_t PANEL_FAST_BLINK_HALF_PERIOD_MS = 100; // the same, fast
constexpr uint16_t PANEL_CODE_ON_MS = 150;
constexpr uint16_t PANEL_CODE_OFF_MS = 250;
constexpr uint16_t PANEL_CODE_PAUSE_MS = 1200;
