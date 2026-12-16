// ============================================================================
//  panel/PanelMode.h  --  what the DIP bank means. Pure logic, no Arduino.h.
//  The settings table: docs/architecture/modules/panel.md
// ============================================================================

#pragma once

#include <stdint.h>

constexpr uint8_t PANEL_DIP_RUN = 1u << 0;    // DIP1: OFF explore, ON speed run
constexpr uint8_t PANEL_DIP_FAST = 1u << 1;   // DIP2: OFF safe, ON fast (only with RUN)
constexpr uint8_t PANEL_DIP_UNUSED = 3u << 2; // DIP3 and DIP4: must be OFF
constexpr uint8_t PANEL_DIP_COUNT = 4;

enum class PanelMode : uint8_t { Explore, SpeedSafe, SpeedFast, Refused };

// All off is explore; bits above the fourth are ignored.
constexpr PanelMode panelDecode(uint8_t dip)
{
    dip &= static_cast<uint8_t>((1u << PANEL_DIP_COUNT) - 1u);
    if ((dip & PANEL_DIP_UNUSED) != 0) {
        return PanelMode::Refused;
    }
    if ((dip & PANEL_DIP_RUN) == 0) {
        return PanelMode::Explore;
    }
    return (dip & PANEL_DIP_FAST) != 0 ? PanelMode::SpeedFast : PanelMode::SpeedSafe;
}

// A speed run without maps is passed as Refused too (RunLoop.h).
constexpr uint8_t panelModeCode(PanelMode mode)
{
    return mode == PanelMode::Refused ? 0 : static_cast<uint8_t>(static_cast<uint8_t>(mode) + 1);
}
