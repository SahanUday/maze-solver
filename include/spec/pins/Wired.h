// ============================================================================
//  spec/pins/Wired.h  --  which operator controls are wired. TEMPORARY (#64): the button is wired
//  on the PCB (D38, decisions/0029) and the flag is set. Checked on the robot 2026-11-30: with the
//  wheels lifted it waited 20 s untouched and started only after a press. Next: delete this file
//  and the no-button start.
// ============================================================================

#pragma once

// false: the run begins by itself, PANEL_START_DELAY_MS after power-up.
// true:  the run waits for a debounced press of PIN_BTN_START.
// A button wired while this is false is ignored, and the robot starts by itself.
constexpr bool BUTTON_WIRED = true;
