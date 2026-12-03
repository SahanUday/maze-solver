// ============================================================================
//  panel/PanelLeds.h  --  what the two LEDs show, from the run's state and the time alone.
//  Pure logic, no Arduino.h. The patterns: docs/architecture/modules/panel.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "panel/PanelMode.h"
#include "spec/tuning/Panel.h"

// Saving: the maps are being written to the EEPROM, the robot standing still: do not touch it.
enum class PanelRun : uint8_t { Waiting, Countdown, Running, Saving, EndedOk, EndedBad };

struct PanelView {
    PanelRun run = PanelRun::Waiting;
    PanelMode mode = PanelMode::Explore;
    bool noCalibration = false; // no usable IR calibration: a walls-only run
};

struct PanelLeds {
    bool status = false;
    bool error = false;
};

// On for the first half period, off for the second, repeating.
constexpr bool panelBlink(uint32_t nowMs, uint16_t halfPeriodMs)
{
    return (nowMs / halfPeriodMs) % 2 == 0;
}

// `n` blinks, then a pause, repeating. n = 0 is never on.
constexpr bool panelCode(uint32_t nowMs, uint8_t n)
{
    const uint32_t blinkMs = PANEL_CODE_ON_MS + PANEL_CODE_OFF_MS;
    const uint32_t cycleMs = n * blinkMs + PANEL_CODE_PAUSE_MS;
    const uint32_t t = nowMs % cycleMs;
    return t < n * blinkMs && t % blinkMs < PANEL_CODE_ON_MS;
}

constexpr PanelLeds panelLeds(const PanelView &view, uint32_t nowMs)
{
    PanelLeds out;
    switch (view.run) {
        case PanelRun::Waiting:
            if (!panelModeBuilt(view.mode)) {
                out.error = panelBlink(nowMs, PANEL_FAST_BLINK_HALF_PERIOD_MS);
                return out;
            }
            out.status = panelCode(nowMs, panelModeCode(view.mode));
            out.error = view.noCalibration && panelBlink(nowMs, PANEL_HEARTBEAT_HALF_PERIOD_MS);
            return out;
        case PanelRun::Countdown:
            out.status = panelBlink(nowMs, PANEL_FAST_BLINK_HALF_PERIOD_MS);
            return out;
        case PanelRun::Running:
            out.status = panelBlink(nowMs, PANEL_HEARTBEAT_HALF_PERIOD_MS);
            return out;
        case PanelRun::Saving:
            out.status =
                true; // both solid for as long as the save lasts: a short save stays visible
            out.error = true;
            return out;
        case PanelRun::EndedOk:
            out.status = true;
            return out;
        case PanelRun::EndedBad:
            out.status = true;
            out.error = true;
            return out;
    }
    return out;
}
