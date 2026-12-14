// ============================================================================
// spec/tuning/MarkerExit.h  --  hand-over to the line after the marker (mission/MarkerExit.h).
// ============================================================================

#pragma once

#include <stdint.h>
#include "spec/measurements/Arena.h"

// ---- Hand-over to the line -------------------------------------- [TUNED] --
// The first line view this far past the gap (skips the dark patch). No line within
// APPROACH_NO_LINE_MM of the marker is `NoLine`.
constexpr float BRIDGE_HANDOVER_MIN_MM = 4.0f;
// Without a seen gap: this far past the marker (the gap read 915-1010 on 2026-10-15).
constexpr float BRIDGE_HANDOVER_NO_GAP_MM = 230.0f;
static_assert(BRIDGE_HANDOVER_NO_GAP_MM > BRIDGE_OUT_BOARD_FROM_MM,
              "the hand-over must come after the board starts");
constexpr float APPROACH_NO_LINE_MM = 400.0f;
